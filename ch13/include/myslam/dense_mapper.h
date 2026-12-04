#pragma once

#ifndef MYSLAM_DENSE_MAPPER_H
#define MYSLAM_DENSE_MAPPER_H

#include <cstdint>
#include <unordered_map>

#include "myslam/camera.h"
#include "myslam/common_include.h"
#include "myslam/frame.h"
#include "myslam/map.h"

namespace myslam {

/** Offline stereo mapper using the final globally optimized keyframe poses. */
class DenseMapper {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    typedef std::shared_ptr<DenseMapper> Ptr;

    DenseMapper();

    bool Build(const Map::Ptr& map, const Camera::Ptr& camera,
               const std::string& output_path) const;

   private:
    struct VoxelKey {
        int x = 0;
        int y = 0;
        int z = 0;

        bool operator==(const VoxelKey& other) const {
            return x == other.x && y == other.y && z == other.z;
        }
    };

    struct VoxelHash {
        std::size_t operator()(const VoxelKey& key) const {
            const std::size_t hx = std::hash<int>()(key.x);
            const std::size_t hy = std::hash<int>()(key.y);
            const std::size_t hz = std::hash<int>()(key.z);
            return hx ^ (hy + 0x9e3779b9u + (hx << 6) + (hx >> 2)) ^
                   (hz + 0x9e3779b9u + (hy << 6) + (hy >> 2));
        }
    };

    struct VoxelValue {
        Vec3 position_sum = Vec3::Zero();
        double intensity_sum = 0.0;
        std::uint32_t count = 0;
    };

    struct TsdfValue {
        float distance = 1.0f;
        float weight = 0.0f;
        float intensity = 0.0f;
    };

    struct MeshVertex {
        Vec3 position = Vec3::Zero();
        float intensity = 0.0f;
    };

    struct MeshTriangle {
        MeshVertex vertices[3];
    };

    struct DenseStats {
        std::size_t sampled_pixels = 0;
        std::size_t valid_disparities = 0;
        std::size_t rejected_left_right = 0;
        std::size_t rejected_depth = 0;
        std::size_t rejected_capacity = 0;
        std::size_t integrated_samples = 0;
        std::size_t raw_triangles = 0;
        std::size_t generated_triangles = 0;
        std::size_t generated_vertices = 0;
        std::size_t removed_component_triangles = 0;
    };

    typedef std::unordered_map<VoxelKey, VoxelValue, VoxelHash> PointVoxelMap;
    typedef std::unordered_map<VoxelKey, TsdfValue, VoxelHash> TsdfVoxelMap;

    bool ComputeDisparities(const Frame::Ptr& frame, cv::Mat& disparity_left,
                            cv::Mat& disparity_right) const;
    bool ProcessPointCloudFrame(const Frame::Ptr& frame,
                                const Camera::Ptr& camera,
                                PointVoxelMap& voxels,
                                DenseStats& stats) const;
    bool ProcessTsdfFrame(const Frame::Ptr& frame, const Camera::Ptr& camera,
                          TsdfVoxelMap& voxels, DenseStats& stats) const;
    bool ValidDepthAt(const cv::Mat& disparity_left,
                      const cv::Mat& disparity_right, int row, int col,
                      const Camera::Ptr& camera, double& depth,
                      DenseStats& stats) const;
    bool SavePointCloudPly(const std::string& output_path,
                           const PointVoxelMap& voxels) const;
    bool SaveTsdfMeshPly(const std::string& output_path,
                         const TsdfVoxelMap& voxels,
                         DenseStats& stats) const;
    void PolygonizeTetrahedron(const VoxelKey keys[4],
                               const TsdfValue* values[4],
                               std::vector<MeshTriangle>& triangles) const;
    MeshVertex InterpolateSurface(const VoxelKey& first_key,
                                  const TsdfValue& first,
                                  const VoxelKey& second_key,
                                  const TsdfValue& second) const;

    bool enabled_ = true;
    std::string mode_ = "tsdf";
    int pixel_stride_ = 2;
    int keyframe_stride_ = 1;
    int min_disparity_ = 0;
    int num_disparities_ = 96;
    int block_size_ = 5;
    int p1_ = 0;
    int p2_ = 0;
    int uniqueness_ratio_ = 10;
    int speckle_window_size_ = 50;
    int speckle_range_ = 2;
    double lr_consistency_ = 1.0;
    double min_depth_ = 0.2;
    double max_depth_ = 20.0;
    double voxel_size_ = 0.03;
    std::size_t max_points_ = 500000;
    std::size_t min_observations_ = 1;
    double tsdf_truncation_ = 0.12;
    double tsdf_max_weight_ = 20.0;
    double tsdf_min_weight_ = 2.0;
    double tsdf_surface_threshold_ = 0.95;
    std::size_t tsdf_max_triangles_ = 2000000;
    std::size_t mesh_min_component_triangles_ = 100;
};

}  // namespace myslam

#endif  // MYSLAM_DENSE_MAPPER_H
