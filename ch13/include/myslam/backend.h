//
// Created by gaoxiang on 19-5-2.
//

#ifndef MYSLAM_BACKEND_H
#define MYSLAM_BACKEND_H

#include "myslam/common_include.h"
#include "myslam/frame.h"
#include "myslam/map.h"
#include "myslam/wheel_odometry.h"
#include <fstream>

namespace myslam {
class Map;

/**
 * 后端
 * 有单独优化线程，在Map更新时启动优化
 * Map更新由前端触发
 */ 
class Backend {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    typedef std::shared_ptr<Backend> Ptr;

    /// 构造函数中启动优化线程并挂起
    Backend();

    // 设置左右目的相机，用于获得内外参
    void SetCameras(Camera::Ptr left, Camera::Ptr right) {
        cam_left_ = left;
        cam_right_ = right;
    }

    /// 设置地图
    void SetMap(std::shared_ptr<Map> map) { map_ = map; }

    /// 触发地图更新，启动优化
    void UpdateMap();

    /// Add a geometrically verified loop. T_current_candidate maps points
    /// from the candidate camera frame into the current camera frame.
    void AddLoopConstraint(
        Frame::Ptr candidate, Frame::Ptr current,
        const SE3& T_current_candidate, int num_inliers,
        const std::vector<std::pair<MapPoint::Ptr, MapPoint::Ptr>>&
            fusion_pairs);

    /// 关闭后端线程
    void Stop();

   private:
    /// 后端线程
    void BackendLoop();

    void GlobalPoseGraphOptimization();

    struct PoseGraphConstraint {
        unsigned long from_id = 0;
        unsigned long to_id = 0;
        SE3 measurement;
        Mat66 information = Mat66::Identity();
        bool is_loop = false;
        std::vector<std::pair<MapPoint::Ptr, MapPoint::Ptr>> fusion_pairs;
    };

    /// Commit BA only if it preserves the accepted loop geometry.
    bool Optimize(Map::KeyframesType& keyframes, Map::LandmarksType& landmarks,
                  const std::vector<PoseGraphConstraint>& constraints = {});

    void BuildOdometryConstraints(const Map::KeyframesType& keyframes);
    // Worker-thread-only diagnostic output; flushed after each global event.
    std::ofstream optimization_report_, pose_report_;
    size_t optimization_event_ = 0;

    std::shared_ptr<Map> map_;
    std::thread backend_thread_;
    std::mutex data_mutex_;

    std::condition_variable map_update_;
    std::atomic<bool> backend_running_;
    bool local_update_pending_ = false;
    bool global_update_pending_ = false;
    std::vector<PoseGraphConstraint> odometry_constraints_;
    std::vector<PoseGraphConstraint> loop_constraints_;
    std::set<std::pair<unsigned long, unsigned long>> odometry_pairs_;

    Camera::Ptr cam_left_ = nullptr, cam_right_ = nullptr;
    bool run_global_ba_ = true;
    int global_ba_max_keyframes_ = 400;
    double pose_graph_huber_delta_ = 3.0;
    WheelOdometryOptions wheel_options_;
};

}  // namespace myslam

#endif  // MYSLAM_BACKEND_H
