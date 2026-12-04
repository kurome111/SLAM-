//
// 这里是一个视觉里程计（Visual Odometry）类的定义。该类负责从数据集读取图像帧，
// 使用前端（Frontend）进行特征检测和匹配，使用后端（Backend）进行优化，
// 并将结果可视化。它包含了初始化、运行和逐步处理数据集的功能。
// 它像项目的“总控”，尽量不直接实现视觉算法。
//
#include "myslam/visual_odometry.h"
#include <algorithm>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <opencv2/core/utils/filesystem.hpp>
#include "myslam/config.h"

namespace myslam {

VisualOdometry::VisualOdometry(const std::string& config_path)
    : config_file_path_(config_path) {}

VisualOdometry::~VisualOdometry() { Shutdown(false); }

bool VisualOdometry::Init() {
    // read from config file
    if (Config::SetParameterFile(config_file_path_) == false) {
        return false;
    }

    const int random_seed = Config::Get<int>("random_seed");
    cv::setRNGSeed(random_seed);
    LOG(INFO) << "OpenCV random seed: " << random_seed;

    dataset_ = Dataset::Ptr(new Dataset(
        Config::Get<std::string>("dataset_dir"),
        Config::Get<int>("max_frames")));
    CHECK_EQ(dataset_->Init(), true);

    return InitializeComponents(dataset_->GetCamera(0),
                                dataset_->GetCamera(1));
}

bool VisualOdometry::InitOnline(Camera::Ptr camera_left,
                                Camera::Ptr camera_right) {
    if (!Config::SetParameterFile(config_file_path_)) return false;
    const int random_seed = Config::Get<int>("random_seed");
    cv::setRNGSeed(random_seed);
    LOG(INFO) << "OpenCV random seed: " << random_seed;
    return InitializeComponents(camera_left, camera_right);
}

bool VisualOdometry::InitializeComponents(Camera::Ptr camera_left,
                                           Camera::Ptr camera_right) {
    if (!camera_left || !camera_right || camera_left->fx_ <= 0.0 ||
        camera_left->fy_ <= 0.0 || camera_left->baseline_ <= 0.0) {
        LOG(ERROR) << "Invalid stereo camera calibration";
        return false;
    }
    camera_left_ = camera_left;
    camera_right_ = camera_right;
    wheel_odometry_enabled_ = Config::GetOr<int>("odometry.enabled", 0) != 0;

    // create components and links
    frontend_ = Frontend::Ptr(new Frontend);
    backend_ = Backend::Ptr(new Backend);
    map_ = Map::Ptr(new Map);
    loop_closing_ = LoopClosing::Ptr(new LoopClosing);
    dense_mapper_ = DenseMapper::Ptr(new DenseMapper);
    if (Config::Get<int>("enable_viewer") != 0) {
        viewer_ = Viewer::Ptr(new Viewer);
    }

    frontend_->SetBackend(backend_);
    frontend_->SetMap(map_);
    frontend_->SetViewer(viewer_);
    frontend_->SetLoopClosing(loop_closing_);
    frontend_->SetCameras(camera_left_, camera_right_);

    backend_->SetMap(map_);
    backend_->SetCameras(camera_left_, camera_right_);

    loop_closing_->SetBackend(backend_);
    loop_closing_->SetMap(map_);
    loop_closing_->SetCamera(camera_left_);

    if (viewer_) viewer_->SetMap(map_);

    inited_ = true;
    shutdown_ = false;
    return true;
}

void VisualOdometry::Run() {
    while (1) {
        LOG(INFO) << "VO is running";
        if (Step() == false) {
            break;
        }
    }

    Shutdown(true);
    LOG(INFO) << "VO exit";
}

void VisualOdometry::Shutdown(bool save_results) {
    if (!inited_ || shutdown_) return;
    shutdown_ = true;
    if (backend_) backend_->Stop();
    if (viewer_) viewer_->Close();
    if (save_results) {
        SaveResults();
        if (dense_mapper_ && camera_left_) {
            dense_mapper_->Build(
                map_, camera_left_,
                Config::Get<std::string>("dense.output_path"));
        }
    }
}

bool VisualOdometry::SaveResults() const {
    const std::string output_dir = Config::Get<std::string>("output_dir");
    if (output_dir.empty()) {
        LOG(WARNING) << "output_dir is empty; map will not be saved";
        return false;
    }
    try {
        cv::utils::fs::createDirectories(output_dir);
    } catch (const cv::Exception& error) {
        LOG(ERROR) << "cannot create output directory " << output_dir
                   << ": " << error.what();
        return false;
    }

    auto keyframes = map_->GetAllKeyFrames();
    std::vector<Frame::Ptr> ordered_keyframes;
    ordered_keyframes.reserve(keyframes.size());
    for (const auto& item : keyframes) ordered_keyframes.push_back(item.second);
    std::sort(ordered_keyframes.begin(), ordered_keyframes.end(),
              [](const Frame::Ptr& lhs, const Frame::Ptr& rhs) {
                  return lhs->keyframe_id_ < rhs->keyframe_id_;
              });

    const std::string keyframe_trajectory_path =
        output_dir + "/keyframe_trajectory.txt";
    std::ofstream keyframe_trajectory(keyframe_trajectory_path);
    keyframe_trajectory << std::fixed << std::setprecision(9);
    for (const auto& frame : ordered_keyframes) {
        const SE3 Twc = frame->Pose().inverse();
        const Eigen::Quaterniond quaternion(Twc.rotationMatrix());
        keyframe_trajectory << frame->time_stamp_ << " "
                            << Twc.translation().x() << " "
                            << Twc.translation().y() << " "
                            << Twc.translation().z() << " " << quaternion.x()
                            << " " << quaternion.y() << " " << quaternion.z()
                            << " " << quaternion.w() << "\n";
    }
    keyframe_trajectory.close();

    const std::string trajectory_path = output_dir + "/trajectory.txt";
    std::ofstream trajectory(trajectory_path);
    trajectory << std::fixed << std::setprecision(9);
    const std::string tracking_path = output_dir + "/tracking.csv";
    std::ofstream tracking(tracking_path);
    tracking << "timestamp,frame_id,status,has_pose\n";
    std::size_t valid_poses = 0;
    std::size_t init_frames = 0;
    std::size_t good_frames = 0;
    std::size_t bad_frames = 0;
    std::size_t lost_frames = 0;
    for (const auto& record : trajectory_records_) {
        const bool valid = record.status == FrontendStatus::TRACKING_GOOD ||
                           record.status == FrontendStatus::TRACKING_BAD;
        switch (record.status) {
            case FrontendStatus::INITING: ++init_frames; break;
            case FrontendStatus::TRACKING_GOOD: ++good_frames; break;
            case FrontendStatus::TRACKING_BAD: ++bad_frames; break;
            case FrontendStatus::LOST: ++lost_frames; break;
        }
        tracking << std::fixed << std::setprecision(9) << record.timestamp
                 << "," << record.frame_id << ","
                 << static_cast<int>(record.status) << "," << valid << "\n";
        if (!valid) continue;
        const SE3 Tcw = record.reference_keyframe
            ? record.T_frame_reference * record.reference_keyframe->Pose()
            : record.fallback_pose;
        const SE3 Twc = Tcw.inverse();
        const Eigen::Quaterniond quaternion(Twc.rotationMatrix());
        trajectory << record.timestamp << " " << Twc.translation().x() << " "
                   << Twc.translation().y() << " " << Twc.translation().z()
                   << " " << quaternion.x() << " " << quaternion.y() << " "
                   << quaternion.z() << " " << quaternion.w() << "\n";
        ++valid_poses;
    }
    trajectory.close();
    tracking.close();

    const auto landmarks = map_->GetAllMapPoints();
    std::vector<Vec3> points;
    points.reserve(landmarks.size());
    for (const auto& item : landmarks) {
        if (item.second->is_outlier_) continue;
        const Vec3 point = item.second->Pos();
        if (point.allFinite()) points.push_back(point);
    }

    const std::string map_path = output_dir + "/map.ply";
    std::ofstream map_file(map_path);
    map_file << "ply\nformat ascii 1.0\n"
             << "element vertex " << points.size() << "\n"
             << "property float x\nproperty float y\nproperty float z\n"
             << "end_header\n";
    map_file << std::fixed << std::setprecision(6);
    for (const auto& point : points) {
        map_file << point.x() << " " << point.y() << " " << point.z() << "\n";
    }
    map_file.close();

    const auto frontend_stats = frontend_->GetStatistics();
    const auto loop_stats = loop_closing_->GetStatistics();
    const std::string statistics_path = output_dir + "/statistics.txt";
    std::ofstream statistics(statistics_path);
    statistics << "frames=" << frontend_stats.frames << "\n"
               << "valid_trajectory_poses=" << valid_poses << "\n"
               << "trajectory_coverage="
               << (frontend_stats.frames > 0
                       ? static_cast<double>(valid_poses) /
                             frontend_stats.frames
                       : 0.0)
               << "\n"
               << "initializing_frames=" << init_frames << "\n"
               << "tracking_good_frames=" << good_frames << "\n"
               << "tracking_bad_frames=" << bad_frames << "\n"
               << "lost_frames=" << lost_frames << "\n"
               << "keyframes=" << ordered_keyframes.size() << "\n"
               << "sparse_landmarks=" << points.size() << "\n"
               << "tracking_lost=" << frontend_stats.tracking_lost << "\n"
               << "relocalization_attempts="
               << frontend_stats.relocalization_attempts << "\n"
               << "relocalization_hypotheses="
               << frontend_stats.relocalization_hypotheses << "\n"
               << "relocalization_confirmed="
               << frontend_stats.relocalization_confirmed << "\n"
               << "relocalization_rejected="
               << frontend_stats.relocalization_rejected << "\n"
               << "local_recovery_attempts="
               << frontend_stats.local_recovery_attempts << "\n"
               << "local_recovery_successes="
               << frontend_stats.local_recovery_successes << "\n"
               << "loop_geometric_candidates="
               << loop_stats.geometric_candidates << "\n"
               << "loop_consistency_pending="
               << loop_stats.consistency_pending << "\n"
               << "accepted_loops=" << loop_stats.accepted_loops << "\n"
               << "frontend_total_seconds=" << total_frontend_time_ << "\n"
               << "frontend_average_ms="
               << (frontend_stats.frames > 0
                       ? 1000.0 * total_frontend_time_ / frontend_stats.frames
                       : 0.0)
               << "\n";
    statistics.close();

    LOG(INFO) << "Saved " << valid_poses << " full-frame poses to "
              << trajectory_path << " and " << ordered_keyframes.size()
              << " keyframe poses to " << keyframe_trajectory_path;
    LOG(INFO) << "Saved " << points.size() << " sparse map points to "
              << map_path;
    return trajectory.good() && keyframe_trajectory.good() && tracking.good() &&
           statistics.good() && map_file.good();
}

bool VisualOdometry::Step() {
    if (!dataset_) return false;
    Frame::Ptr new_frame = dataset_->NextFrame();
    if (new_frame == nullptr) return false;

    return ProcessFrame(new_frame);
}

bool VisualOdometry::AddStereoFrame(double timestamp, const cv::Mat& left,
                                    const cv::Mat& right, const SE3* T_odom_camera) {
    if (!inited_ || shutdown_ || left.empty() || right.empty() ||
        left.size() != right.size()) {
        return false;
    }
    auto frame = Frame::CreateFrame();
    frame->time_stamp_ = timestamp;
    frame->left_img_ = left.clone();
    frame->right_img_ = right.clone();
    if (T_odom_camera && T_odom_camera->matrix().allFinite()) {
        frame->has_wheel_odometry_ = true;
        frame->T_odom_camera_ = *T_odom_camera;
    }
    return ProcessFrame(frame);
}

bool VisualOdometry::ProcessFrame(const Frame::Ptr& new_frame) {
    if (!new_frame || !frontend_) return false;
    if (wheel_odometry_enabled_ && !new_frame->has_wheel_odometry_) {
        LOG(WARNING) << "Wheel fusion requires exact image-time odometry; frame rejected";
        return false;
    }

    auto t1 = std::chrono::steady_clock::now();
    Frontend::TrackingResult result;
    bool success = frontend_->AddFrame(new_frame, &result);
    auto t2 = std::chrono::steady_clock::now();
    auto time_used =
        std::chrono::duration_cast<std::chrono::duration<double>>(t2 - t1);
    total_frontend_time_ += time_used.count();
    TrajectoryRecord record;
    record.timestamp = new_frame->time_stamp_;
    record.frame_id = new_frame->id_;
    record.status = frontend_->GetStatus();
    record.reference_keyframe = result.reference_keyframe;
    record.fallback_pose = result.pose;
    record.T_frame_reference = result.T_frame_reference;
    trajectory_records_.push_back(record);
    current_frame_ = new_frame;
    LOG(INFO) << "VO cost time: " << time_used.count() << " seconds.";
    return success;
}

std::vector<VisualOdometry::PoseSample> VisualOdometry::GetTrajectory() const {
    // A trajectory message must contain one coherent optimization snapshot.
    std::unique_lock<std::mutex> lock(map_->UpdateMutex());
    std::vector<PoseSample> samples;
    samples.reserve(trajectory_records_.size());
    for (const auto& record : trajectory_records_) {
        if (record.status != FrontendStatus::TRACKING_GOOD &&
            record.status != FrontendStatus::TRACKING_BAD) {
            continue;
        }
        const SE3 T_c_w = record.reference_keyframe
            ? record.T_frame_reference * record.reference_keyframe->Pose()
            : record.fallback_pose;
        samples.push_back(
            {record.timestamp, record.frame_id, record.status, T_c_w.inverse()});
    }
    return samples;
}

}  // namespace myslam
