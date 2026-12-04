#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include <Eigen/Core>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/eigen.hpp>

#include "myslam/config.h"
#include "myslam/dataset.h"
#include "myslam/dense_mapper.h"

namespace {

constexpr int max_voxels = 3000000;
constexpr int max_triangles = 3000000;

struct Calibration {
    cv::Mat camera_matrix;
    cv::Mat distortion;
    cv::Mat body_from_camera;
    cv::Size size;
};

Calibration ReadCalibration(const std::string& path) {
    std::ifstream source(path);
    if (!source) throw std::runtime_error("cannot read " + path);
    std::ostringstream data;
    data << "%YAML:1.0\n---\n" << source.rdbuf();
    cv::FileStorage yaml(data.str(), cv::FileStorage::READ | cv::FileStorage::MEMORY);
    if (!yaml.isOpened()) throw std::runtime_error("invalid calibration: " + path);

    const auto read = [&yaml](const char* name, std::size_t count) {
        std::vector<double> values;
        yaml[name] >> values;
        if (values.size() != count) throw std::runtime_error("invalid calibration field");
        return values;
    };
    const auto k = read("intrinsics", 4);
    const auto resolution = read("resolution", 2);
    std::vector<double> transform;
    yaml["T_BS"]["data"] >> transform;
    if (transform.size() != 16) throw std::runtime_error("invalid T_BS");
    Calibration calibration;
    calibration.camera_matrix = (cv::Mat_<double>(3, 3) <<
        k[0], 0.0, k[2], 0.0, k[1], k[3], 0.0, 0.0, 1.0);
    calibration.distortion = cv::Mat(read("distortion_coefficients", 4), true);
    calibration.body_from_camera = cv::Mat(transform, true).reshape(1, 4);
    calibration.size = cv::Size(static_cast<int>(resolution[0]),
                                static_cast<int>(resolution[1]));
    return calibration;
}

SE3 BodyFromRectifiedLeft(const std::string& dataset, const myslam::Camera& camera) {
    const auto left = ReadCalibration(dataset + "/cam0/sensor.yaml");
    const auto right = ReadCalibration(dataset + "/cam1/sensor.yaml");
    const cv::Mat right_from_left = right.body_from_camera.inv() * left.body_from_camera;
    cv::Mat left_rotation, right_rotation, projection0, projection1, q;
    // Match Dataset::InitEuroc, which rectifies at full resolution, then halves the images.
    cv::stereoRectify(left.camera_matrix, left.distortion, right.camera_matrix, right.distortion,
                      left.size, right_from_left(cv::Rect(0, 0, 3, 3)),
                      right_from_left(cv::Rect(3, 0, 1, 3)), left_rotation, right_rotation,
                      projection0, projection1, q, cv::CALIB_ZERO_DISPARITY, 0.0, left.size);
    if (std::abs(camera.fx_ - projection0.at<double>(0, 0) * .5) > 1e-6 ||
        std::abs(camera.cx_ - projection0.at<double>(0, 2) * .5) > 1e-6 ||
        std::abs(camera.baseline_ -
                 std::abs(projection1.at<double>(0, 3) / projection1.at<double>(0, 0))) > 1e-6) {
        throw std::runtime_error("rectification does not match ch13 Dataset");
    }
    Mat33 body_rotation, rect_from_left;
    Vec3 body_translation;
    cv::cv2eigen(left.body_from_camera(cv::Rect(0, 0, 3, 3)), body_rotation);
    cv::cv2eigen(left.body_from_camera(cv::Rect(3, 0, 1, 3)), body_translation);
    cv::cv2eigen(left_rotation, rect_from_left);
    return SE3(body_rotation * rect_from_left.transpose(), body_translation);
}

struct TimedPose {
    double timestamp;
    SE3 world_from_body;
};

std::vector<TimedPose, Eigen::aligned_allocator<TimedPose>> ReadTrajectory(const std::string& path) {
    std::ifstream file(path);
    if (!file) throw std::runtime_error("cannot read " + path);
    std::vector<TimedPose, Eigen::aligned_allocator<TimedPose>> selected;
    double previous = 0;
    std::string line;
    while (std::getline(file, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream row(line);
        double timestamp, x, y, z, qx, qy, qz, qw;
        if (!(row >> timestamp >> x >> y >> z >> qx >> qy >> qz >> qw) ||
            !std::isfinite(timestamp) || timestamp <= previous) {
            throw std::runtime_error("invalid or unordered body trajectory");
        }
        previous = timestamp;
        const Vec3 position(x, y, z);
        const Eigen::Quaterniond rotation(qw, qx, qy, qz);
        if (!position.allFinite() || !rotation.coeffs().allFinite() || rotation.norm() < .5) {
            throw std::runtime_error("invalid body pose");
        }
        selected.push_back({timestamp, SE3(rotation.normalized(), position)});
    }
    if (selected.size() < 2) throw std::runtime_error("body trajectory is too short");
    return selected;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 5) {
        std::cerr << "Usage: fuse_euroc_tsdf <config> <mav0> <body_trajectory.tum> <output.ply>\n";
        return 2;
    }
    google::InitGoogleLogging(argv[0]);
    FLAGS_stderrthreshold = google::GLOG_WARNING;
    cv::setNumThreads(1);
    try {
        if (!myslam::Config::SetParameterFile(argv[1])) return 1;
        myslam::Config::SetOverride("enable_dense_mapping", "1");
        myslam::Config::SetOverride("dense.mode", "tsdf");
        myslam::Config::SetOverride("dense.keyframe_stride", "1");
        myslam::Config::SetOverride("dense.voxel_size", "0.05");
        myslam::Config::SetOverride("dense.tsdf_truncation", "0.15");
        myslam::Config::SetOverride("dense.min_depth", "0.35");
        myslam::Config::SetOverride("dense.max_depth", "5.0");
        myslam::Config::SetOverride("dense.max_points", std::to_string(max_voxels));
        myslam::Config::SetOverride("dense.tsdf_max_triangles", std::to_string(max_triangles));

        const auto poses = ReadTrajectory(argv[3]);
        myslam::Dataset dataset(argv[2]);
        if (!dataset.Init()) return 1;
        const auto camera = dataset.GetCamera(0);
        const SE3 body_from_rectified = BodyFromRectifiedLeft(argv[2], *camera);
        const auto map = std::make_shared<myslam::Map>();

        constexpr double tolerance = .001;  // TUM stores seconds, float round-off is sub-microsecond.
        std::size_t matched = 0;
        while (matched < poses.size()) {
            auto frame = dataset.NextFrame();
            if (!frame) break;
            const auto& pose = poses[matched];
            if (frame->time_stamp_ < pose.timestamp - tolerance) continue;
            if (std::abs(frame->time_stamp_ - pose.timestamp) > tolerance) break;

            // TUM stores T_world_body. The dense mapper expects T_rectified_camera_world.
            frame->SetPose((pose.world_from_body * body_from_rectified).inverse());
            frame->SetKeyFrame();
            map->InsertKeyFrame(frame);
            ++matched;
        }
        if (matched != poses.size()) {
            throw std::runtime_error("no stereo pair near trajectory timestamp " +
                                     std::to_string(poses[matched].timestamp));
        }
        std::cout << "Matched " << matched << " calibrated stereo pairs to body poses." << std::endl;
        const myslam::DenseMapper mapper;
        if (!mapper.Build(map, camera, argv[4])) return 1;
        std::ofstream stats(std::string(argv[4]) + ".stats.txt", std::ios::app);
        stats << "triangle_limit=" << max_triangles << '\n';
        stats.close();
        return stats ? 0 : 1;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
