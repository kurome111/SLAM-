#pragma once

#ifndef MYSLAM_LOOP_CLOSING_H
#define MYSLAM_LOOP_CLOSING_H

#include <DBoW3/DBoW3.h>
#include <opencv2/features2d.hpp>

#include "myslam/camera.h"
#include "myslam/common_include.h"
#include "myslam/feature.h"
#include "myslam/frame.h"
#include "myslam/mappoint.h"

namespace myslam {

class Backend;
class Map;

/**
 * ORB/DBoW3 loop detector. The visual frontend remains LK optical flow;
 * ORB is extracted only for keyframe retrieval and geometric verification.
 */
class LoopClosing {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    typedef std::shared_ptr<LoopClosing> Ptr;

    LoopClosing();

    void SetBackend(std::shared_ptr<Backend> backend) { backend_ = backend; }
    void SetMap(std::shared_ptr<Map> map) { map_ = map; }
    void SetCamera(Camera::Ptr camera) { camera_ = camera; }

    bool AddKeyFrame(Frame::Ptr keyframe);
    bool RecoverLocalMap(Frame::Ptr frame, SE3& T_c_w, int& num_inliers);
    bool Relocalize(Frame::Ptr frame, SE3& T_c_w, int& num_inliers);
    bool IsEnabled() const { return enabled_; }
    bool IsLoopDetectionEnabled() const { return loop_detection_enabled_; }
    bool IsRelocalizationEnabled() const { return relocalization_enabled_; }

    struct Statistics {
        std::size_t geometric_candidates = 0;
        std::size_t consistency_pending = 0;
        std::size_t accepted_loops = 0;
    };
    Statistics GetStatistics() const { return statistics_; }

   private:
    struct LoopKeyFrame {
        Frame::Ptr frame;
        std::vector<cv::KeyPoint> keypoints;
        cv::Mat descriptors;
        std::vector<Vec3> points3d;
        std::vector<MapPoint::Ptr> map_points;
    };

    bool ExtractLoopFeatures(Frame::Ptr frame, LoopKeyFrame& loop_frame);
    bool VerifyCandidate(const LoopKeyFrame& candidate,
                         const LoopKeyFrame& current,
                         SE3& T_current_candidate, int& num_inliers,
                         std::vector<std::pair<MapPoint::Ptr,
                                               MapPoint::Ptr>>& fusion_pairs) const;
    Feature::Ptr FindMappedFeature(Frame::Ptr frame,
                                   const cv::Point2f& point) const;

    bool enabled_ = false;
    bool loop_detection_enabled_ = false;
    bool relocalization_enabled_ = false;
    int num_orb_features_ = 1000;
    int min_keyframe_gap_ = 30;
    int max_candidates_ = 5;
    int min_inliers_ = 25;
    int loop_cooldown_ = 20;
    double min_bow_score_ = 0.03;
    double match_ratio_ = 0.75;
    double min_inlier_ratio_ = 0.45;
    double pnp_reprojection_error_ = 2.5;
    double pnp_max_rmse_ = 2.0;
    int pnp_min_grid_cells_ = 6;
    int local_max_keyframes_ = 10;
    int local_min_inliers_ = 25;
    double local_min_inlier_ratio_ = 0.35;
    double max_depth_ = 30.0;
    int consistency_required_ = 2;
    int consistency_window_ = 5;
    double max_motion_translation_error_ = 3.0;
    double max_motion_rotation_error_ = 1.0;
    unsigned long pending_candidate_id_ = 0;
    int pending_consistency_count_ = 0;
    Statistics statistics_;
    unsigned long last_loop_keyframe_id_ = 0;
    bool has_detected_loop_ = false;

    Camera::Ptr camera_ = nullptr;
    std::shared_ptr<Backend> backend_ = nullptr;
    std::shared_ptr<Map> map_ = nullptr;
    cv::Ptr<cv::ORB> orb_;
    std::unique_ptr<DBoW3::Vocabulary> vocabulary_;
    std::unique_ptr<DBoW3::Database> database_;
    std::vector<LoopKeyFrame> keyframes_;
};

}  // namespace myslam

#endif  // MYSLAM_LOOP_CLOSING_H
