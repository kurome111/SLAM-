#pragma once
#ifndef MYSLAM_VISUAL_ODOMETRY_H
#define MYSLAM_VISUAL_ODOMETRY_H

#include "myslam/backend.h"
#include "myslam/common_include.h"
#include "myslam/dataset.h"
#include "myslam/dense_mapper.h"
#include "myslam/frontend.h"
#include "myslam/loop_closing.h"
#include "myslam/viewer.h"

namespace myslam {

/**
这里是一个视觉里程计（Visual Odometry）类的定义。该类负责从数据集读取图像帧，
使用前端（Frontend）进行特征检测和匹配，使用后端（Backend）进行优化，
并将结果可视化。它包含了初始化、运行和逐步处理数据集的功能。
它像项目的“总控”，尽量不直接实现视觉算法。
 */
class VisualOdometry {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    typedef std::shared_ptr<VisualOdometry> Ptr;

    /// constructor with config file
    explicit VisualOdometry(const std::string& config_path);
    ~VisualOdometry();

    /**
     * do initialization things before run
     * @return true if success
     */
    bool Init();

    /// Initialize the same SLAM pipeline for externally supplied stereo frames.
    bool InitOnline(Camera::Ptr camera_left, Camera::Ptr camera_right);

    /**
     * start vo in the dataset
     */
    void Run();

    /**
     * Make a step forward in dataset
     */
    bool Step();

    /// Process a synchronized, rectified stereo pair.
    bool AddStereoFrame(double timestamp, const cv::Mat& left,
                        const cv::Mat& right, const SE3* T_odom_camera = nullptr);

    /// Stop the backend and optionally save the current trajectory and maps.
    void Shutdown(bool save_results = true);

    /// 获取前端状态
    FrontendStatus GetFrontendStatus() const {
        return frontend_ ? frontend_->GetStatus() : FrontendStatus::LOST;
    }

    Frame::Ptr GetCurrentFrame() const { return current_frame_; }
    Map::Ptr GetMap() const { return map_; }

    struct PoseSample {
        double timestamp = 0.0;
        unsigned long frame_id = 0;
        FrontendStatus status = FrontendStatus::LOST;
        SE3 T_w_c;
    };

    /// Returns the trajectory using the latest optimized keyframe poses.
    std::vector<PoseSample> GetTrajectory() const;

   private:
    bool SaveResults() const;
    bool InitializeComponents(Camera::Ptr camera_left,
                              Camera::Ptr camera_right);
    bool ProcessFrame(const Frame::Ptr& frame);

    struct TrajectoryRecord {
        double timestamp = 0.0;
        unsigned long frame_id = 0;
        FrontendStatus status = FrontendStatus::LOST;
        Frame::Ptr reference_keyframe = nullptr;
        SE3 T_frame_reference;
        SE3 fallback_pose;
    };

    bool inited_ = false;
    bool shutdown_ = false;
    bool wheel_odometry_enabled_ = false;
    std::string config_file_path_;

    Frontend::Ptr frontend_ = nullptr;
    Backend::Ptr backend_ = nullptr;
    Map::Ptr map_ = nullptr;
    LoopClosing::Ptr loop_closing_ = nullptr;
    DenseMapper::Ptr dense_mapper_ = nullptr;
    Viewer::Ptr viewer_ = nullptr;
    Camera::Ptr camera_left_ = nullptr;
    Camera::Ptr camera_right_ = nullptr;
    Frame::Ptr current_frame_ = nullptr;

    // dataset
    Dataset::Ptr dataset_ = nullptr;
    std::vector<TrajectoryRecord> trajectory_records_;
    double total_frontend_time_ = 0.0;
};
}  // namespace myslam

#endif  // MYSLAM_VISUAL_ODOMETRY_H
