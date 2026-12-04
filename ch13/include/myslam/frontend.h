#pragma once
#ifndef MYSLAM_FRONTEND_H
#define MYSLAM_FRONTEND_H

#include <opencv2/features2d.hpp>

#include "myslam/common_include.h"
#include "myslam/frame.h"
#include "myslam/map.h"
#include "myslam/wheel_odometry.h"

namespace myslam {

class Backend;
class LoopClosing;
class Viewer;

enum class FrontendStatus { INITING, TRACKING_GOOD, TRACKING_BAD, LOST };

/**
 * 前端
 * 估计当前帧Pose，在满足关键帧条件时向地图加入关键帧并触发优化
 */
class Frontend {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    typedef std::shared_ptr<Frontend> Ptr;

    Frontend();

    /// 外部接口，添加一个帧并计算其定位结果
    struct TrackingResult {
        Frame::Ptr reference_keyframe;
        SE3 T_frame_reference;
        SE3 pose;
    };
    bool AddFrame(Frame::Ptr frame, TrackingResult* result = nullptr);

    /// Set函数
    void SetMap(Map::Ptr map) { map_ = map; }

    void SetBackend(std::shared_ptr<Backend> backend) { backend_ = backend; }

    void SetViewer(std::shared_ptr<Viewer> viewer) { viewer_ = viewer; }

    void SetLoopClosing(std::shared_ptr<LoopClosing> loop_closing) {
        loop_closing_ = loop_closing;
    }

    FrontendStatus GetStatus() const { return status_; }

    Frame::Ptr GetLastKeyframe() const { return last_keyframe_; }

    struct Statistics {
        std::size_t frames = 0;
        std::size_t tracking_lost = 0;
        std::size_t relocalization_attempts = 0;
        std::size_t relocalization_hypotheses = 0;
        std::size_t relocalization_confirmed = 0;
        std::size_t relocalization_rejected = 0;
        std::size_t local_recovery_attempts = 0;
        std::size_t local_recovery_successes = 0;
    };

    Statistics GetStatistics() const { return statistics_; }

    void SetCameras(Camera::Ptr left, Camera::Ptr right) {
        camera_left_ = left;
        camera_right_ = right;
    }

   private:
    /**
     * Track in normal mode
     * @return true if success
     */
    bool Track();

    /**
     * Reset when lost
     * @return true if success
     */
    bool Reset();

    /**
     * Track with last frame
     * @return num of tracked points
     */
    int TrackLastFrame();

    /**
     * estimate current frame's pose
     * @return num of inliers
     */
    int EstimateCurrentPose();
    bool WheelPosePrior(SE3& pose) const;

    /**
     * set current frame as a keyframe and insert it into backend
     * @return true if success
     */
    bool InsertKeyframe();

    /**
     * Try init the frontend with stereo images saved in current_frame_
     * @return true if success
     */
    bool StereoInit();

    /**
     * Detect features in left image in current_frame_
     * keypoints will be saved in current_frame_
     * @return
     */
    int DetectFeatures();

    /**
     * Find the corresponding features in right image of current_frame_
     * @return num of features found
     */
    int FindFeaturesInRight();

    /**
     * Build the initial map with single image
     * @return true if succeed
     */
    bool BuildInitMap();

    /**
     * Triangulate the 2D points in current frame
     * @return num of triangulated points
     */
    int TriangulateNewPoints();

    /**
     * Set the features in keyframe as new observation of the map points
     */
    void SetObservationsForKeyFrame();

    // data
    FrontendStatus status_ = FrontendStatus::INITING;

    Frame::Ptr current_frame_ = nullptr;  // 当前帧
    Frame::Ptr last_frame_ = nullptr;     // 上一帧
    Frame::Ptr last_keyframe_ = nullptr;  // 最近插入的关键帧
    Camera::Ptr camera_left_ = nullptr;   // 左侧相机
    Camera::Ptr camera_right_ = nullptr;  // 右侧相机

    Map::Ptr map_ = nullptr;
    std::shared_ptr<Backend> backend_ = nullptr;
    std::shared_ptr<LoopClosing> loop_closing_ = nullptr;
    std::shared_ptr<Viewer> viewer_ = nullptr;

    SE3 relative_motion_;  // 当前帧与上一帧的相对运动，用于估计当前帧pose初值
    SE3 last_frame_relative_pose_;  // Last frame relative to last_keyframe_.
    WheelOdometryOptions wheel_options_;

    int tracking_inliers_ = 0;  // inliers, used for testing new keyframes

    // params
    int num_features_ = 200;
    int num_features_init_ = 100;
    int num_features_tracking_ = 50;
    int num_features_tracking_bad_ = 20;
    int num_features_needed_for_keyframe_ = 80;
    int grid_rows_ = 3;
    int grid_cols_ = 4;
    double lk_max_error_ = 12.0;
    double lk_max_fb_error_ = 1.0;
    double stereo_max_y_error_ = 1.5;
    double stereo_min_disparity_ = 0.5;
    double stereo_max_depth_ = 30.0;
    int keyframe_min_interval_ = 6;
    double keyframe_min_translation_ = 0.20;
    double keyframe_min_rotation_ = 0.15;

    bool relocalization_pending_ = false;
    Statistics statistics_;

    // utilities
    cv::Ptr<cv::GFTTDetector> gftt_;  // feature detector in opencv
};

}  // namespace myslam

#endif  // MYSLAM_FRONTEND_H
