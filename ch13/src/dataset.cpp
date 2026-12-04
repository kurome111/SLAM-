#include "myslam/dataset.h"
#include "myslam/frame.h"

#include <boost/format.hpp>
#include <fstream>
#include <sstream>
#include <opencv2/opencv.hpp>
using namespace std;

// 这是一个数据集（Dataset）类的实现。该类负责从指定路径加载图像数据集，
// 支持KITTI和EuRoC两种数据集格式。
// 它提供了初始化方法和获取下一帧图像的方法。对于EuRoC数据集，它还处理了相机标定和图像的去畸变与校正。

namespace myslam {

namespace {

struct EurocCameraCalibration {
    cv::Mat K;
    cv::Mat distortion;
    cv::Mat T_BS;
    cv::Size resolution;
};

bool FileExists(const std::string& path) {
    std::ifstream file(path);
    return file.good();
}

std::vector<double> ReadSequence(const cv::FileNode& node) {
    std::vector<double> values;
    for (auto it = node.begin(); it != node.end(); ++it) {
        values.push_back(static_cast<double>(*it));
    }
    return values;
}

bool ReadEurocCalibration(const std::string& path,
                          EurocCameraCalibration& calibration) {
    std::ifstream input(path);
    if (!input) return false;

    std::stringstream buffer;
    buffer << input.rdbuf();
    const std::string yaml = "%YAML:1.0\n---\n" + buffer.str();
    cv::FileStorage storage(yaml,
                            cv::FileStorage::READ | cv::FileStorage::MEMORY);
    if (!storage.isOpened()) return false;

    const auto intrinsics = ReadSequence(storage["intrinsics"]);
    const auto distortion = ReadSequence(storage["distortion_coefficients"]);
    const auto resolution = ReadSequence(storage["resolution"]);
    const auto transform = ReadSequence(storage["T_BS"]["data"]);
    if (intrinsics.size() != 4 || distortion.size() != 4 ||
        resolution.size() != 2 || transform.size() != 16) {
        return false;
    }

    calibration.K = (cv::Mat_<double>(3, 3) <<
        intrinsics[0], 0.0, intrinsics[2],
        0.0, intrinsics[1], intrinsics[3],
        0.0, 0.0, 1.0);
    calibration.distortion = (cv::Mat_<double>(1, 4) <<
        distortion[0], distortion[1], distortion[2], distortion[3]);
    calibration.resolution = cv::Size(static_cast<int>(resolution[0]),
                                      static_cast<int>(resolution[1]));
    calibration.T_BS = cv::Mat(4, 4, CV_64F);
    for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
            calibration.T_BS.at<double>(row, col) = transform[row * 4 + col];
        }
    }
    return true;
}

struct CsvImage {
    std::string timestamp;
    std::string filename;
};

bool ReadEurocCsv(const std::string& path, std::vector<CsvImage>& images) {
    std::ifstream input(path);
    if (!input) return false;

    std::string line;
    while (std::getline(input, line)) {
        if (line.empty() || line[0] == '#') continue;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        const auto comma = line.find(',');
        if (comma == std::string::npos) continue;
        images.push_back({line.substr(0, comma), line.substr(comma + 1)});
    }
    return !images.empty();
}

}  // namespace

Dataset::Dataset(const std::string& dataset_path, int max_frames)
    : dataset_path_(dataset_path), max_frames_(max_frames) {}

bool Dataset::Init() {
    if (FileExists(dataset_path_ + "/cam0/sensor.yaml") &&
        FileExists(dataset_path_ + "/cam1/sensor.yaml")) {
        dataset_type_ = DatasetType::EUROC;
        return InitEuroc();
    }

    dataset_type_ = DatasetType::KITTI;
    return InitKitti();
}

bool Dataset::InitKitti() {
    ifstream fin(dataset_path_ + "/calib.txt");
    if (!fin) {
        LOG(ERROR) << "cannot find " << dataset_path_ << "/calib.txt!";
        return false;
    }

    for (int i = 0; i < 4; ++i) {
        char camera_name[3];
        for (int k = 0; k < 3; ++k) {
            fin >> camera_name[k];
        }
        double projection_data[12];
        for (int k = 0; k < 12; ++k) {
            fin >> projection_data[k];
        }
        Mat33 K;
        K << projection_data[0], projection_data[1], projection_data[2],
            projection_data[4], projection_data[5], projection_data[6],
            projection_data[8], projection_data[9], projection_data[10];
        Vec3 t;
        t << projection_data[3], projection_data[7], projection_data[11];
        t = K.inverse() * t;
        K = K * 0.5;
        Camera::Ptr new_camera(new Camera(K(0, 0), K(1, 1), K(0, 2), K(1, 2),
                                          t.norm(), SE3(SO3(), t)));
        cameras_.push_back(new_camera);
        LOG(INFO) << "Camera " << i << " extrinsics: " << t.transpose();
    }
    fin.close();
    current_image_index_ = 0;
    LOG(INFO) << "Loaded KITTI dataset from " << dataset_path_;
    return true;
}

bool Dataset::InitEuroc() {
    EurocCameraCalibration left, right;
    if (!ReadEurocCalibration(dataset_path_ + "/cam0/sensor.yaml", left) ||
        !ReadEurocCalibration(dataset_path_ + "/cam1/sensor.yaml", right)) {
        LOG(ERROR) << "cannot read EuRoC camera calibration from "
                   << dataset_path_;
        return false;
    }
    if (left.resolution != right.resolution) {
        LOG(ERROR) << "EuRoC stereo camera resolutions do not match";
        return false;
    }

    std::vector<CsvImage> left_images, right_images;
    if (!ReadEurocCsv(dataset_path_ + "/cam0/data.csv", left_images) ||
        !ReadEurocCsv(dataset_path_ + "/cam1/data.csv", right_images)) {
        LOG(ERROR) << "cannot read EuRoC camera CSV files from "
                   << dataset_path_;
        return false;
    }

    size_t left_index = 0, right_index = 0;
    while (left_index < left_images.size() &&
           right_index < right_images.size()) {
        if (left_images[left_index].timestamp <
            right_images[right_index].timestamp) {
            ++left_index;
            continue;
        }
        if (right_images[right_index].timestamp <
            left_images[left_index].timestamp) {
            ++right_index;
            continue;
        }
        StereoImage stereo;
        stereo.timestamp = std::stod(left_images[left_index].timestamp) * 1e-9;
        stereo.left_path = dataset_path_ + "/cam0/data/" +
                           left_images[left_index].filename;
        stereo.right_path = dataset_path_ + "/cam1/data/" +
                            right_images[right_index].filename;
        stereo_images_.push_back(stereo);
        ++left_index;
        ++right_index;
    }
    if (stereo_images_.empty()) {
        LOG(ERROR) << "no synchronized EuRoC stereo images found";
        return false;
    }

    // EuRoC T_BS maps sensor coordinates to the body frame. OpenCV expects
    // the transform from cam0 to cam1.
    const cv::Mat T_10 = right.T_BS.inv() * left.T_BS;
    const cv::Mat R_10 = T_10(cv::Rect(0, 0, 3, 3)).clone();
    const cv::Mat t_10 = T_10(cv::Rect(3, 0, 1, 3)).clone();

    cv::Mat R_left, R_right, P_left, P_right, Q;
    cv::stereoRectify(left.K, left.distortion, right.K, right.distortion,
                      left.resolution, R_10, t_10, R_left, R_right,
                      P_left, P_right, Q, cv::CALIB_ZERO_DISPARITY, 0.0,
                      left.resolution);
    cv::initUndistortRectifyMap(left.K, left.distortion, R_left, P_left,
                                left.resolution, CV_32FC1,
                                left_map_x_, left_map_y_);
    cv::initUndistortRectifyMap(right.K, right.distortion, R_right, P_right,
                                right.resolution, CV_32FC1,
                                right_map_x_, right_map_y_);

    constexpr double image_scale = 0.5;
    const double fx = P_left.at<double>(0, 0) * image_scale;
    const double fy = P_left.at<double>(1, 1) * image_scale;
    const double cx = P_left.at<double>(0, 2) * image_scale;
    const double cy = P_left.at<double>(1, 2) * image_scale;
    const Vec3 right_translation(
        P_right.at<double>(0, 3) / P_right.at<double>(0, 0),
        P_right.at<double>(1, 3) / P_right.at<double>(1, 1), 0.0);
    const double baseline = right_translation.norm();

    cameras_.clear();
    cameras_.push_back(Camera::Ptr(
        new Camera(fx, fy, cx, cy, baseline, SE3())));
    cameras_.push_back(Camera::Ptr(new Camera(
        fx, fy, cx, cy, baseline, SE3(SO3(), right_translation))));
    current_image_index_ = 0;

    LOG(INFO) << "Loaded EuRoC dataset with " << stereo_images_.size()
              << " synchronized stereo frames";
    LOG(INFO) << "Rectified camera: fx=" << fx << ", fy=" << fy
              << ", cx=" << cx << ", cy=" << cy
              << ", baseline=" << baseline;
    return true;
}

Frame::Ptr Dataset::NextFrame() {
    if (max_frames_ > 0 && current_image_index_ >= max_frames_) {
        LOG(INFO) << "Reached configured max_frames=" << max_frames_;
        return nullptr;
    }

    cv::Mat image_left, image_right;
    double timestamp = 0.0;
    if (dataset_type_ == DatasetType::EUROC) {
        if (current_image_index_ >= static_cast<int>(stereo_images_.size())) {
            return nullptr;
        }
        const auto& stereo = stereo_images_[current_image_index_];
        const cv::Mat raw_left = cv::imread(stereo.left_path,
                                            cv::IMREAD_GRAYSCALE);
        const cv::Mat raw_right = cv::imread(stereo.right_path,
                                             cv::IMREAD_GRAYSCALE);
        if (!raw_left.empty() && !raw_right.empty()) {
            cv::remap(raw_left, image_left, left_map_x_, left_map_y_,
                      cv::INTER_LINEAR);
            cv::remap(raw_right, image_right, right_map_x_, right_map_y_,
                      cv::INTER_LINEAR);
        }
        timestamp = stereo.timestamp;
    } else {
        boost::format fmt("%s/image_%d/%06d.png");
        image_left = cv::imread(
            (fmt % dataset_path_ % 0 % current_image_index_).str(),
            cv::IMREAD_GRAYSCALE);
        image_right = cv::imread(
            (fmt % dataset_path_ % 1 % current_image_index_).str(),
            cv::IMREAD_GRAYSCALE);
    }

    if (image_left.empty() || image_right.empty()) {
        LOG(WARNING) << "cannot find images at index " << current_image_index_;
        return nullptr;
    }

    cv::Mat image_left_resized, image_right_resized;
    cv::resize(image_left, image_left_resized, cv::Size(), 0.5, 0.5,
               cv::INTER_NEAREST);
    cv::resize(image_right, image_right_resized, cv::Size(), 0.5, 0.5,
               cv::INTER_NEAREST);

    auto new_frame = Frame::CreateFrame();
    new_frame->left_img_ = image_left_resized;
    new_frame->right_img_ = image_right_resized;
    new_frame->time_stamp_ = timestamp;
    current_image_index_++;
    return new_frame;
}

}  // namespace myslam
