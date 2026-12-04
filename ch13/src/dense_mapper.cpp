#include "myslam/dense_mapper.h"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <numeric>
#include <sys/stat.h>

#include <opencv2/calib3d.hpp>

#include "myslam/config.h"

namespace myslam {

namespace {

bool EnsureParentDirectory(const std::string& path) {
    const std::size_t slash = path.find_last_of('/');
    if (slash == std::string::npos) return true;
    const std::string directory = path.substr(0, slash);
    if (directory.empty()) return true;
    if (mkdir(directory.c_str(), 0755) != 0 && errno != EEXIST) {
        LOG(ERROR) << "cannot create dense map directory " << directory;
        return false;
    }
    return true;
}

int ReadPositiveMultipleOf16(const std::string& key, int fallback) {
    const int value = Config::Get<int>(key);
    if (value <= 0) return fallback;
    return std::max(16, ((value + 15) / 16) * 16);
}

struct QuantizedVertexKey {
    std::int64_t x = 0;
    std::int64_t y = 0;
    std::int64_t z = 0;

    bool operator==(const QuantizedVertexKey& other) const {
        return x == other.x && y == other.y && z == other.z;
    }
};

struct QuantizedVertexHash {
    std::size_t operator()(const QuantizedVertexKey& key) const {
        const std::size_t hx = std::hash<std::int64_t>()(key.x);
        const std::size_t hy = std::hash<std::int64_t>()(key.y);
        const std::size_t hz = std::hash<std::int64_t>()(key.z);
        return hx ^ (hy + 0x9e3779b97f4a7c15ULL + (hx << 6) + (hx >> 2)) ^
               (hz + 0x9e3779b97f4a7c15ULL + (hy << 6) + (hy >> 2));
    }
};

class DisjointSet {
   public:
    explicit DisjointSet(std::size_t size) : parent_(size), rank_(size, 0) {
        std::iota(parent_.begin(), parent_.end(), 0);
    }

    std::size_t Find(std::size_t value) {
        if (parent_[value] != value) parent_[value] = Find(parent_[value]);
        return parent_[value];
    }

    void Union(std::size_t first, std::size_t second) {
        first = Find(first);
        second = Find(second);
        if (first == second) return;
        if (rank_[first] < rank_[second]) std::swap(first, second);
        parent_[second] = first;
        if (rank_[first] == rank_[second]) ++rank_[first];
    }

   private:
    std::vector<std::size_t> parent_;
    std::vector<std::uint8_t> rank_;
};

}  // namespace

DenseMapper::DenseMapper() {
    enabled_ = Config::Get<int>("enable_dense_mapping") != 0;
    if (!enabled_) {
        LOG(INFO) << "Dense mapping is disabled";
        return;
    }

    mode_ = Config::Get<std::string>("dense.mode");
    std::transform(mode_.begin(), mode_.end(), mode_.begin(), ::tolower);
    if (mode_ != "pointcloud" && mode_ != "tsdf") {
        LOG(WARNING) << "Unknown dense.mode '" << mode_
                     << "', falling back to tsdf";
        mode_ = "tsdf";
    }
    pixel_stride_ = std::max(1, Config::Get<int>("dense.pixel_stride"));
    keyframe_stride_ =
        std::max(1, Config::Get<int>("dense.keyframe_stride"));
    min_disparity_ = Config::Get<int>("dense.min_disparity");
    num_disparities_ = ReadPositiveMultipleOf16(
        "dense.num_disparities", num_disparities_);
    block_size_ = std::max(3, Config::Get<int>("dense.block_size"));
    if (block_size_ % 2 == 0) ++block_size_;
    p1_ = Config::Get<int>("dense.p1");
    p2_ = Config::Get<int>("dense.p2");
    uniqueness_ratio_ = Config::Get<int>("dense.uniqueness_ratio");
    speckle_window_size_ = Config::Get<int>("dense.speckle_window_size");
    speckle_range_ = Config::Get<int>("dense.speckle_range");
    lr_consistency_ = Config::Get<double>("dense.lr_consistency");
    min_depth_ = Config::Get<double>("dense.min_depth");
    max_depth_ = Config::Get<double>("dense.max_depth");
    voxel_size_ = Config::Get<double>("dense.voxel_size");
    max_points_ = static_cast<std::size_t>(
        std::max(1, Config::Get<int>("dense.max_points")));
    min_observations_ = static_cast<std::size_t>(
        std::max(1, Config::Get<int>("dense.min_observations")));
    tsdf_truncation_ = Config::Get<double>("dense.tsdf_truncation");
    tsdf_max_weight_ = Config::Get<double>("dense.tsdf_max_weight");
    tsdf_min_weight_ = Config::Get<double>("dense.tsdf_min_weight");
    tsdf_surface_threshold_ =
        Config::Get<double>("dense.tsdf_surface_threshold");
    tsdf_max_triangles_ = static_cast<std::size_t>(
        std::max(1, Config::Get<int>("dense.tsdf_max_triangles")));
    mesh_min_component_triangles_ = static_cast<std::size_t>(
        std::max(1, Config::Get<int>("dense.mesh_min_component_triangles")));

    if (p1_ <= 0) p1_ = 8 * block_size_ * block_size_;
    if (p2_ <= p1_) p2_ = 32 * block_size_ * block_size_;
    uniqueness_ratio_ = std::max(0, std::min(100, uniqueness_ratio_));
    speckle_window_size_ = std::max(0, speckle_window_size_);
    speckle_range_ = std::max(0, speckle_range_);
    if (!std::isfinite(lr_consistency_) || lr_consistency_ <= 0.0) {
        lr_consistency_ = 1.0;
    }
    if (voxel_size_ <= 0.0) voxel_size_ = 0.04;
    if (max_depth_ <= min_depth_) max_depth_ = 12.0;
    if (tsdf_truncation_ < 2.0 * voxel_size_) {
        tsdf_truncation_ = 3.0 * voxel_size_;
    }
    if (tsdf_max_weight_ < 1.0) tsdf_max_weight_ = 20.0;
    if (tsdf_min_weight_ < 1.0) tsdf_min_weight_ = 1.0;
    tsdf_surface_threshold_ =
        std::max(0.05, std::min(1.0, tsdf_surface_threshold_));
}

bool DenseMapper::Build(const Map::Ptr& map, const Camera::Ptr& camera,
                        const std::string& output_path) const {
    if (!enabled_) return true;
    if (!map || !camera || output_path.empty()) {
        LOG(ERROR) << "Dense mapper has invalid map, camera, or output path";
        return false;
    }

    auto keyframes = map->GetAllKeyFrames();
    std::vector<Frame::Ptr> ordered;
    ordered.reserve(keyframes.size());
    for (const auto& item : keyframes) ordered.push_back(item.second);
    std::sort(ordered.begin(), ordered.end(),
              [](const Frame::Ptr& lhs, const Frame::Ptr& rhs) {
                  return lhs->keyframe_id_ < rhs->keyframe_id_;
              });
    if (ordered.empty()) {
        LOG(WARNING) << "Dense mapper received an empty map";
        return false;
    }

    DenseStats stats;
    int processed_frames = 0;
    std::size_t fused_voxels = 0;
    bool saved = false;
    if (mode_ == "tsdf") {
        TsdfVoxelMap voxels;
        voxels.reserve(std::min(max_points_, ordered.size() * 15000));
        for (std::size_t i = 0; i < ordered.size(); i += keyframe_stride_) {
            if (ProcessTsdfFrame(ordered[i], camera, voxels, stats)) {
                ++processed_frames;
            }
        }
        saved = SaveTsdfMeshPly(output_path, voxels, stats);
        fused_voxels = voxels.size();
        LOG(INFO) << "TSDF mesh fused " << processed_frames << " keyframes, "
                  << voxels.size() << " voxels and "
                  << stats.generated_triangles << " triangles: "
                  << output_path;
    } else {
        PointVoxelMap voxels;
        voxels.reserve(std::min(max_points_, ordered.size() * 10000));
        for (std::size_t i = 0; i < ordered.size(); i += keyframe_stride_) {
            if (ProcessPointCloudFrame(ordered[i], camera, voxels, stats)) {
                ++processed_frames;
            }
        }
        saved = SavePointCloudPly(output_path, voxels);
        fused_voxels = voxels.size();
        LOG(INFO) << "Dense point cloud fused " << processed_frames
                  << " keyframes into " << voxels.size() << " voxels: "
                  << output_path;
    }

    LOG(INFO) << "Dense statistics: sampled=" << stats.sampled_pixels
              << ", valid_disparity=" << stats.valid_disparities
              << ", rejected_lr=" << stats.rejected_left_right
              << ", rejected_depth=" << stats.rejected_depth
              << ", integrated_samples=" << stats.integrated_samples
              << ", rejected_capacity=" << stats.rejected_capacity;
    std::ofstream report(output_path + ".stats.txt");
    if (report) {
        report << "mode=" << mode_ << "\n"
               << "available_keyframes=" << ordered.size() << "\n"
               << "processed_keyframes=" << processed_frames << "\n"
               << "fused_voxels=" << fused_voxels << "\n"
               << "raw_triangles=" << stats.raw_triangles << "\n"
               << "triangles=" << stats.generated_triangles << "\n"
               << "vertices=" << stats.generated_vertices << "\n"
               << "removed_component_triangles="
               << stats.removed_component_triangles << "\n"
               << "sampled_pixels=" << stats.sampled_pixels << "\n"
               << "valid_disparities=" << stats.valid_disparities << "\n"
               << "rejected_left_right=" << stats.rejected_left_right << "\n"
               << "rejected_depth=" << stats.rejected_depth << "\n"
               << "integrated_samples=" << stats.integrated_samples << "\n"
               << "rejected_capacity=" << stats.rejected_capacity << "\n";
    }
    return saved;
}

bool DenseMapper::ComputeDisparities(const Frame::Ptr& frame,
                                     cv::Mat& disparity_left,
                                     cv::Mat& disparity_right) const {
    if (!frame || frame->left_img_.empty() || frame->right_img_.empty()) {
        return false;
    }
    cv::Ptr<cv::StereoSGBM> stereo = cv::StereoSGBM::create(
        min_disparity_, num_disparities_, block_size_, p1_, p2_, 1, 63,
        uniqueness_ratio_, speckle_window_size_, speckle_range_,
        cv::StereoSGBM::MODE_SGBM_3WAY);
    cv::Ptr<cv::StereoSGBM> reverse = cv::StereoSGBM::create(
        -(min_disparity_ + num_disparities_ - 1), num_disparities_,
        block_size_, p1_, p2_, 1, 63, uniqueness_ratio_,
        speckle_window_size_, speckle_range_, cv::StereoSGBM::MODE_SGBM_3WAY);
    stereo->compute(frame->left_img_, frame->right_img_, disparity_left);
    reverse->compute(frame->right_img_, frame->left_img_, disparity_right);
    return !disparity_left.empty() && !disparity_right.empty();
}

bool DenseMapper::ValidDepthAt(const cv::Mat& disparity_left,
                               const cv::Mat& disparity_right, int row,
                               int col, const Camera::Ptr& camera,
                               double& depth, DenseStats& stats) const {
    ++stats.sampled_pixels;
    const double disparity =
        static_cast<double>(disparity_left.at<short>(row, col)) / 16.0;
    if (!std::isfinite(disparity) ||
        disparity <= static_cast<double>(min_disparity_) + 1.0) {
        return false;
    }
    ++stats.valid_disparities;

    const int right_col = cvRound(static_cast<double>(col) - disparity);
    if (right_col < block_size_ ||
        right_col >= disparity_right.cols - block_size_) {
        ++stats.rejected_left_right;
        return false;
    }
    const double reverse_disparity =
        static_cast<double>(disparity_right.at<short>(row, right_col)) / 16.0;
    if (!std::isfinite(reverse_disparity) ||
        reverse_disparity >= -static_cast<double>(min_disparity_) - 1.0 ||
        std::abs(disparity + reverse_disparity) > lr_consistency_) {
        ++stats.rejected_left_right;
        return false;
    }

    depth = camera->fx_ * camera->baseline_ / disparity;
    if (!std::isfinite(depth) || depth < min_depth_ || depth > max_depth_) {
        ++stats.rejected_depth;
        return false;
    }
    return true;
}

bool DenseMapper::ProcessPointCloudFrame(const Frame::Ptr& frame,
                                         const Camera::Ptr& camera,
                                         PointVoxelMap& voxels,
                                         DenseStats& stats) const {
    cv::Mat disparity_left, disparity_right;
    if (!ComputeDisparities(frame, disparity_left, disparity_right)) return false;

    const SE3 T_c_w = frame->Pose();
    for (int row = block_size_; row < frame->left_img_.rows - block_size_;
         row += pixel_stride_) {
        for (int col = block_size_; col < frame->left_img_.cols - block_size_;
             col += pixel_stride_) {
            double depth = 0.0;
            if (!ValidDepthAt(disparity_left, disparity_right, row, col, camera,
                              depth, stats)) {
                continue;
            }
            const Vec3 point_camera = camera->pixel2camera(Vec2(col, row), depth);
            const Vec3 point_world = camera->camera2world(point_camera, T_c_w);
            if (!point_world.allFinite()) continue;

            const VoxelKey key{
                static_cast<int>(std::floor(point_world.x() / voxel_size_)),
                static_cast<int>(std::floor(point_world.y() / voxel_size_)),
                static_cast<int>(std::floor(point_world.z() / voxel_size_))};
            auto iter = voxels.find(key);
            if (iter == voxels.end() && voxels.size() >= max_points_) {
                ++stats.rejected_capacity;
                continue;
            }
            if (iter == voxels.end()) iter = voxels.emplace(key, VoxelValue()).first;
            VoxelValue& value = iter->second;
            value.position_sum += point_world;
            value.intensity_sum += frame->left_img_.at<uchar>(row, col);
            ++value.count;
            ++stats.integrated_samples;
        }
    }
    return true;
}

bool DenseMapper::ProcessTsdfFrame(const Frame::Ptr& frame,
                                   const Camera::Ptr& camera,
                                   TsdfVoxelMap& voxels,
                                   DenseStats& stats) const {
    cv::Mat disparity_left, disparity_right;
    if (!ComputeDisparities(frame, disparity_left, disparity_right)) return false;

    const SE3 T_c_w = frame->Pose();
    const double integration_step = std::max(0.5 * voxel_size_, 0.005);
    for (int row = block_size_; row < frame->left_img_.rows - block_size_;
         row += pixel_stride_) {
        for (int col = block_size_; col < frame->left_img_.cols - block_size_;
             col += pixel_stride_) {
            double depth = 0.0;
            if (!ValidDepthAt(disparity_left, disparity_right, row, col, camera,
                              depth, stats)) {
                continue;
            }

            const double intensity = frame->left_img_.at<uchar>(row, col);
            VoxelKey previous_key;
            bool has_previous = false;
            for (double offset = -tsdf_truncation_;
                 offset <= tsdf_truncation_ + 0.5 * integration_step;
                 offset += integration_step) {
                const double sample_depth = depth + offset;
                if (sample_depth <= min_depth_) continue;
                const Vec3 point_camera =
                    camera->pixel2camera(Vec2(col, row), sample_depth);
                const Vec3 point_world =
                    camera->camera2world(point_camera, T_c_w);
                if (!point_world.allFinite()) continue;
                const VoxelKey key{
                    static_cast<int>(std::floor(point_world.x() / voxel_size_)),
                    static_cast<int>(std::floor(point_world.y() / voxel_size_)),
                    static_cast<int>(std::floor(point_world.z() / voxel_size_))};
                if (has_previous && key == previous_key) continue;
                previous_key = key;
                has_previous = true;

                auto iter = voxels.find(key);
                if (iter == voxels.end() && voxels.size() >= max_points_) {
                    ++stats.rejected_capacity;
                    continue;
                }
                if (iter == voxels.end()) {
                    iter = voxels.emplace(key, TsdfValue()).first;
                }

                TsdfValue& value = iter->second;
                const float observation = static_cast<float>(std::max(
                    -1.0, std::min(1.0, -offset / tsdf_truncation_)));
                const float old_weight = value.weight;
                const float added_weight =
                    old_weight < tsdf_max_weight_ ? 1.0f : 0.0f;
                if (added_weight > 0.0f) {
                    const float total_weight = old_weight + added_weight;
                    value.distance =
                        (value.distance * old_weight + observation) /
                        total_weight;
                    value.intensity =
                        (value.intensity * old_weight + intensity) /
                        total_weight;
                    value.weight = total_weight;
                    ++stats.integrated_samples;
                }
            }
        }
    }
    return true;
}

bool DenseMapper::SavePointCloudPly(const std::string& output_path,
                                    const PointVoxelMap& voxels) const {
    if (!EnsureParentDirectory(output_path)) return false;
    std::ofstream output(output_path);
    if (!output) {
        LOG(ERROR) << "cannot open dense map output " << output_path;
        return false;
    }

    std::size_t output_points = 0;
    for (const auto& item : voxels) {
        if (item.second.count >= min_observations_) ++output_points;
    }
    output << "ply\nformat ascii 1.0\n"
           << "element vertex " << output_points << "\n"
           << "property float x\nproperty float y\nproperty float z\n"
           << "property uchar red\nproperty uchar green\nproperty uchar blue\n"
           << "end_header\n";
    output << std::fixed << std::setprecision(6);
    for (const auto& item : voxels) {
        const VoxelValue& value = item.second;
        if (value.count < min_observations_) continue;
        const Vec3 point = value.position_sum / value.count;
        const int gray = std::max(0, std::min(
            255, static_cast<int>(std::round(
                     value.intensity_sum / static_cast<double>(value.count)))));
        output << point.x() << " " << point.y() << " " << point.z() << " "
               << gray << " " << gray << " " << gray << "\n";
    }
    return output.good();
}

DenseMapper::MeshVertex DenseMapper::InterpolateSurface(
    const VoxelKey& first_key, const TsdfValue& first,
    const VoxelKey& second_key, const TsdfValue& second) const {
    const double denominator = first.distance - second.distance;
    const double alpha = std::abs(denominator) > 1e-6
                             ? first.distance / denominator
                             : 0.5;
    const double clamped = std::max(0.0, std::min(1.0, alpha));
    const Vec3 first_position(
        (first_key.x + 0.5) * voxel_size_,
        (first_key.y + 0.5) * voxel_size_,
        (first_key.z + 0.5) * voxel_size_);
    const Vec3 second_position(
        (second_key.x + 0.5) * voxel_size_,
        (second_key.y + 0.5) * voxel_size_,
        (second_key.z + 0.5) * voxel_size_);
    MeshVertex vertex;
    vertex.position = first_position + clamped * (second_position - first_position);
    vertex.intensity = static_cast<float>(
        first.intensity + clamped * (second.intensity - first.intensity));
    return vertex;
}

void DenseMapper::PolygonizeTetrahedron(
    const VoxelKey keys[4], const TsdfValue* values[4],
    std::vector<MeshTriangle>& triangles) const {
    std::vector<int> negative;
    std::vector<int> positive;
    for (int i = 0; i < 4; ++i) {
        (values[i]->distance < 0.0f ? negative : positive).push_back(i);
    }
    if (negative.empty() || positive.empty()) return;

    auto interpolate = [&](int first, int second) {
        return InterpolateSurface(keys[first], *values[first], keys[second],
                                  *values[second]);
    };
    if (negative.size() == 1 || positive.size() == 1) {
        const bool single_is_negative = negative.size() == 1;
        const int single = single_is_negative ? negative[0] : positive[0];
        const std::vector<int>& others =
            single_is_negative ? positive : negative;
        MeshTriangle triangle;
        triangle.vertices[0] = interpolate(single, others[0]);
        triangle.vertices[1] = interpolate(single, others[1]);
        triangle.vertices[2] = interpolate(single, others[2]);
        if (!single_is_negative) std::swap(triangle.vertices[1], triangle.vertices[2]);
        triangles.push_back(triangle);
        return;
    }

    const MeshVertex ac = interpolate(negative[0], positive[0]);
    const MeshVertex ad = interpolate(negative[0], positive[1]);
    const MeshVertex bc = interpolate(negative[1], positive[0]);
    const MeshVertex bd = interpolate(negative[1], positive[1]);
    MeshTriangle first;
    first.vertices[0] = ac;
    first.vertices[1] = bc;
    first.vertices[2] = ad;
    triangles.push_back(first);
    MeshTriangle second;
    second.vertices[0] = ad;
    second.vertices[1] = bc;
    second.vertices[2] = bd;
    triangles.push_back(second);
}

bool DenseMapper::SaveTsdfMeshPly(const std::string& output_path,
                                  const TsdfVoxelMap& voxels,
                                  DenseStats& stats) const {
    std::vector<MeshTriangle> triangles;
    triangles.reserve(std::min(tsdf_max_triangles_, voxels.size() * 2));
    const std::array<VoxelKey, 8> offsets = {{
        {0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0},
        {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}}};
    constexpr int tetrahedra[6][4] = {
        {0, 1, 2, 6}, {0, 2, 3, 6}, {0, 3, 7, 6},
        {0, 7, 4, 6}, {0, 4, 5, 6}, {0, 5, 1, 6}};

    for (const auto& item : voxels) {
        VoxelKey keys[8];
        const TsdfValue* values[8] = {};
        bool complete = true;
        float min_distance = 1.0f;
        float max_distance = -1.0f;
        float min_absolute_distance = 1.0f;
        for (int corner = 0; corner < 8; ++corner) {
            keys[corner] = {item.first.x + offsets[corner].x,
                            item.first.y + offsets[corner].y,
                            item.first.z + offsets[corner].z};
            const auto found = voxels.find(keys[corner]);
            if (found == voxels.end() ||
                found->second.weight < tsdf_min_weight_) {
                complete = false;
                break;
            }
            values[corner] = &found->second;
            min_distance = std::min(min_distance, found->second.distance);
            max_distance = std::max(max_distance, found->second.distance);
            min_absolute_distance = std::min(
                min_absolute_distance, std::abs(found->second.distance));
        }
        if (!complete || min_distance >= 0.0f || max_distance <= 0.0f ||
            min_absolute_distance > tsdf_surface_threshold_) {
            continue;
        }
        for (const auto& tetrahedron : tetrahedra) {
            VoxelKey tetra_keys[4];
            const TsdfValue* tetra_values[4];
            for (int vertex = 0; vertex < 4; ++vertex) {
                const int index = tetrahedron[vertex];
                tetra_keys[vertex] = keys[index];
                tetra_values[vertex] = values[index];
            }
            PolygonizeTetrahedron(tetra_keys, tetra_values, triangles);
            if (triangles.size() >= tsdf_max_triangles_) break;
        }
        if (triangles.size() >= tsdf_max_triangles_) break;
    }
    if (triangles.size() > tsdf_max_triangles_) {
        triangles.resize(tsdf_max_triangles_);
    }
    stats.raw_triangles = triangles.size();
    if (triangles.empty()) {
        LOG(ERROR) << "TSDF contains no extractable surface; lower "
                   << "dense.tsdf_min_weight or check stereo depth";
        return false;
    }
    struct IndexedVertex {
        Vec3 position = Vec3::Zero();
        Vec3 normal = Vec3::Zero();
        double intensity_sum = 0.0;
        std::uint32_t samples = 0;
    };
    typedef std::array<std::uint32_t, 3> Face;
    std::vector<IndexedVertex> indexed_vertices;
    std::vector<Face> faces;
    indexed_vertices.reserve(triangles.size());
    faces.reserve(triangles.size());
    std::unordered_map<QuantizedVertexKey, std::uint32_t,
                       QuantizedVertexHash> vertex_lookup;
    vertex_lookup.reserve(triangles.size());
    const double quantization = std::max(1e-7, voxel_size_ * 1e-5);

    auto vertex_index = [&](const MeshVertex& vertex) {
        const QuantizedVertexKey key{
            static_cast<std::int64_t>(
                std::llround(vertex.position.x() / quantization)),
            static_cast<std::int64_t>(
                std::llround(vertex.position.y() / quantization)),
            static_cast<std::int64_t>(
                std::llround(vertex.position.z() / quantization))};
        const auto found = vertex_lookup.find(key);
        if (found != vertex_lookup.end()) {
            IndexedVertex& existing = indexed_vertices[found->second];
            existing.intensity_sum += vertex.intensity;
            ++existing.samples;
            return found->second;
        }
        const std::uint32_t index =
            static_cast<std::uint32_t>(indexed_vertices.size());
        IndexedVertex value;
        value.position = vertex.position;
        value.intensity_sum = vertex.intensity;
        value.samples = 1;
        indexed_vertices.push_back(value);
        vertex_lookup.emplace(key, index);
        return index;
    };

    for (const auto& triangle : triangles) {
        Face face{{vertex_index(triangle.vertices[0]),
                   vertex_index(triangle.vertices[1]),
                   vertex_index(triangle.vertices[2])}};
        if (face[0] == face[1] || face[1] == face[2] ||
            face[0] == face[2]) {
            continue;
        }
        const Vec3 cross =
            (indexed_vertices[face[1]].position -
             indexed_vertices[face[0]].position)
                .cross(indexed_vertices[face[2]].position -
                       indexed_vertices[face[0]].position);
        if (!cross.allFinite() || cross.squaredNorm() < 1e-16) continue;
        faces.push_back(face);
    }
    triangles.clear();
    triangles.shrink_to_fit();

    DisjointSet components(indexed_vertices.size());
    for (const auto& face : faces) {
        components.Union(face[0], face[1]);
        components.Union(face[1], face[2]);
    }
    std::unordered_map<std::size_t, std::size_t> component_face_counts;
    component_face_counts.reserve(faces.size() / 4 + 1);
    for (const auto& face : faces) {
        ++component_face_counts[components.Find(face[0])];
    }

    std::vector<Face> filtered_faces;
    filtered_faces.reserve(faces.size());
    for (const auto& face : faces) {
        const std::size_t component = components.Find(face[0]);
        if (component_face_counts[component] >=
            mesh_min_component_triangles_) {
            filtered_faces.push_back(face);
        }
    }
    stats.removed_component_triangles = faces.size() - filtered_faces.size();
    faces.clear();
    faces.shrink_to_fit();

    const std::uint32_t invalid_index =
        std::numeric_limits<std::uint32_t>::max();
    std::vector<std::uint32_t> remap(indexed_vertices.size(), invalid_index);
    std::vector<IndexedVertex> compact_vertices;
    compact_vertices.reserve(indexed_vertices.size());
    for (auto& face : filtered_faces) {
        for (std::uint32_t& index : face) {
            if (remap[index] == invalid_index) {
                remap[index] =
                    static_cast<std::uint32_t>(compact_vertices.size());
                compact_vertices.push_back(indexed_vertices[index]);
            }
            index = remap[index];
        }
    }
    indexed_vertices.swap(compact_vertices);

    for (const auto& face : filtered_faces) {
        const Vec3 normal =
            (indexed_vertices[face[1]].position -
             indexed_vertices[face[0]].position)
                .cross(indexed_vertices[face[2]].position -
                       indexed_vertices[face[0]].position);
        indexed_vertices[face[0]].normal += normal;
        indexed_vertices[face[1]].normal += normal;
        indexed_vertices[face[2]].normal += normal;
    }
    for (auto& vertex : indexed_vertices) {
        const double norm = vertex.normal.norm();
        vertex.normal = norm > 1e-12 ? vertex.normal / norm : Vec3(0, 0, 1);
    }
    stats.generated_vertices = indexed_vertices.size();
    stats.generated_triangles = filtered_faces.size();
    if (filtered_faces.empty()) {
        LOG(ERROR) << "Mesh filtering removed all TSDF triangles; lower "
                   << "dense.mesh_min_component_triangles";
        return false;
    }

    if (!EnsureParentDirectory(output_path)) return false;
    std::ofstream output(output_path);
    if (!output) {
        LOG(ERROR) << "cannot open TSDF mesh output " << output_path;
        return false;
    }

    output << "ply\nformat ascii 1.0\n"
           << "comment generated by ch13 sparse TSDF mapper\n"
           << "element vertex " << indexed_vertices.size() << "\n"
           << "property float x\nproperty float y\nproperty float z\n"
           << "property float nx\nproperty float ny\nproperty float nz\n"
           << "property uchar red\nproperty uchar green\nproperty uchar blue\n"
           << "element face " << filtered_faces.size() << "\n"
           << "property list uchar int vertex_indices\n"
           << "end_header\n";
    output << std::fixed << std::setprecision(6);
    for (const auto& vertex : indexed_vertices) {
        const int gray = std::max(0, std::min(
            255, static_cast<int>(std::round(
                     vertex.intensity_sum / std::max(1u, vertex.samples)))));
        output << vertex.position.x() << " " << vertex.position.y() << " "
               << vertex.position.z() << " " << vertex.normal.x() << " "
               << vertex.normal.y() << " " << vertex.normal.z() << " "
               << gray << " " << gray << " " << gray << "\n";
    }
    for (const auto& face : filtered_faces) {
        output << "3 " << face[0] << " " << face[1] << " " << face[2]
               << "\n";
    }
    return output.good();
}

}  // namespace myslam
