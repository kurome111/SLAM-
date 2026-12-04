#include "myslam/loop_closing.h"

#include <cmath>
#include <limits>
#include <set>
#include <unordered_set>

#include <opencv2/calib3d.hpp>
#include <opencv2/opencv.hpp>

#include "myslam/backend.h"
#include "myslam/config.h"
#include "myslam/wheel_odometry.h"

namespace myslam {

namespace {

std::vector<cv::DMatch> MutualRatioMatches(const cv::Mat& first,
                                           const cv::Mat& second,
                                           double ratio) {
    std::vector<cv::DMatch> mutual_matches;
    if (first.empty() || second.empty()) return mutual_matches;

    cv::BFMatcher matcher(cv::NORM_HAMMING);
    std::vector<std::vector<cv::DMatch>> forward;
    std::vector<std::vector<cv::DMatch>> backward;
    matcher.knnMatch(first, second, forward, 2);
    matcher.knnMatch(second, first, backward, 2);

    std::vector<int> backward_best(second.rows, -1);
    for (const auto& matches : backward) {
        if (matches.size() < 2 ||
            matches[0].distance >= ratio * matches[1].distance) {
            continue;
        }
        backward_best[matches[0].queryIdx] = matches[0].trainIdx;
    }

    for (const auto& matches : forward) {
        if (matches.size() < 2 ||
            matches[0].distance >= ratio * matches[1].distance) {
            continue;
        }
        const auto& match = matches[0];
        if (match.trainIdx >= 0 && match.trainIdx < second.rows &&
            backward_best[match.trainIdx] == match.queryIdx) {
            mutual_matches.push_back(match);
        }
    }
    return mutual_matches;
}

bool ValidateRefinedPnP(const std::vector<cv::Point3f>& object_points,
                        const std::vector<cv::Point2f>& image_points,
                        const cv::Mat& K, const cv::Mat& rvec,
                        const cv::Mat& tvec, const cv::Size& image_size,
                        int min_grid_cells, double max_rmse) {
    if (object_points.size() < 4 ||
        object_points.size() != image_points.size()) {
        return false;
    }
    std::vector<cv::Point2f> projected;
    cv::projectPoints(object_points, rvec, tvec, K, cv::Mat(), projected);
    double squared_error = 0.0;
    std::set<int> occupied_cells;
    constexpr int kGridCols = 4;
    constexpr int kGridRows = 3;
    for (size_t i = 0; i < image_points.size(); ++i) {
        const cv::Point2f residual = projected[i] - image_points[i];
        squared_error += residual.dot(residual);
        const int col = std::max(0, std::min(
            kGridCols - 1,
            static_cast<int>(image_points[i].x * kGridCols /
                             std::max(1, image_size.width))));
        const int row = std::max(0, std::min(
            kGridRows - 1,
            static_cast<int>(image_points[i].y * kGridRows /
                             std::max(1, image_size.height))));
        occupied_cells.insert(row * kGridCols + col);
    }
    const double rmse =
        std::sqrt(squared_error / static_cast<double>(image_points.size()));
    return std::isfinite(rmse) && rmse <= max_rmse &&
           static_cast<int>(occupied_cells.size()) >= min_grid_cells;
}

SE3 CvPoseToSE3(const cv::Mat& rvec, const cv::Mat& tvec) {
    cv::Mat rotation;
    cv::Rodrigues(rvec, rotation);
    Mat33 rotation_eigen;
    Vec3 translation_eigen;
    for (int row = 0; row < 3; ++row) {
        translation_eigen[row] = tvec.at<double>(row);
        for (int col = 0; col < 3; ++col) {
            rotation_eigen(row, col) = rotation.at<double>(row, col);
        }
    }
    return SE3(SO3(rotation_eigen), translation_eigen);
}

}  // namespace

LoopClosing::LoopClosing() {
    loop_detection_enabled_ =
        Config::Get<int>("enable_loop_closing") != 0;
    relocalization_enabled_ =
        Config::Get<int>("enable_relocalization") != 0;
    enabled_ = loop_detection_enabled_ || relocalization_enabled_;
    if (!enabled_) {
        LOG(INFO) << "ORB place recognition is disabled";
        return;
    }

    num_orb_features_ = Config::Get<int>("loop.num_features");
    min_keyframe_gap_ = Config::Get<int>("loop.min_keyframe_gap");
    max_candidates_ = Config::Get<int>("loop.max_candidates");
    min_inliers_ = Config::Get<int>("loop.min_inliers");
    loop_cooldown_ = Config::Get<int>("loop.cooldown");
    min_bow_score_ = Config::Get<double>("loop.min_bow_score");
    match_ratio_ = Config::Get<double>("loop.match_ratio");
    min_inlier_ratio_ = Config::Get<double>("loop.min_inlier_ratio");
    pnp_reprojection_error_ =
        Config::Get<double>("loop.pnp_reprojection_error");
    pnp_max_rmse_ = Config::Get<double>("loop.pnp_max_rmse");
    pnp_min_grid_cells_ = Config::Get<int>("loop.pnp_min_grid_cells");
    local_max_keyframes_ = Config::Get<int>("local_map.max_keyframes");
    local_min_inliers_ = Config::Get<int>("local_map.min_inliers");
    local_min_inlier_ratio_ =
        Config::Get<double>("local_map.min_inlier_ratio");
    consistency_required_ =
        std::max(1, Config::Get<int>("loop.consistency_required"));
    consistency_window_ =
        std::max(0, Config::Get<int>("loop.consistency_window"));
    max_motion_translation_error_ =
        Config::Get<double>("loop.max_motion_translation_error");
    max_motion_rotation_error_ =
        Config::Get<double>("loop.max_motion_rotation_error");
    max_depth_ = Config::Get<double>("loop.max_depth");

    const std::string vocabulary_path =
        Config::Get<std::string>("loop.vocabulary_path");
    vocabulary_.reset(new DBoW3::Vocabulary(vocabulary_path));
    if (vocabulary_->empty()) {
        LOG(ERROR) << "Cannot load DBoW3 vocabulary: " << vocabulary_path;
        enabled_ = false;
        return;
    }

    database_.reset(new DBoW3::Database(*vocabulary_, false, 0));
    database_->allocate(3000, num_orb_features_);
    orb_ = cv::ORB::create(num_orb_features_);
    LOG(INFO) << "Loaded ORB vocabulary from " << vocabulary_path;
}

bool LoopClosing::AddKeyFrame(Frame::Ptr keyframe) {
    if (!enabled_ || !camera_ || !backend_) return false;

    LoopKeyFrame current;
    if (!ExtractLoopFeatures(keyframe, current)) {
        LOG(WARNING) << "No ORB descriptors for keyframe "
                     << keyframe->keyframe_id_;
        return false;
    }

    bool loop_detected = false;
    const bool cooldown_finished =
        !has_detected_loop_ ||
        keyframe->keyframe_id_ > last_loop_keyframe_id_ + loop_cooldown_;

    bool observed_consistent_candidate = false;
    if (loop_detection_enabled_ && cooldown_finished &&
        keyframes_.size() > static_cast<size_t>(min_keyframe_gap_)) {
        const int max_id =
            static_cast<int>(keyframes_.size()) - min_keyframe_gap_ - 1;
        DBoW3::QueryResults results;
        database_->query(current.descriptors, results, max_candidates_, max_id);

        for (const auto& result : results) {
            if (result.Score < min_bow_score_ ||
                result.Id >= keyframes_.size()) {
                continue;
            }

            SE3 T_current_candidate;
            int num_inliers = 0;
            std::vector<std::pair<MapPoint::Ptr, MapPoint::Ptr>> fusion_pairs;
            const auto& candidate = keyframes_[result.Id];
            if (!VerifyCandidate(candidate, current, T_current_candidate,
                                 num_inliers, fusion_pairs)) {
                continue;
            }

            ++statistics_.geometric_candidates;
            observed_consistent_candidate = true;
            const unsigned long candidate_id =
                candidate.frame->keyframe_id_;
            const unsigned long id_difference =
                candidate_id > pending_candidate_id_
                    ? candidate_id - pending_candidate_id_
                    : pending_candidate_id_ - candidate_id;
            if (pending_consistency_count_ > 0 &&
                id_difference <=
                    static_cast<unsigned long>(consistency_window_)) {
                ++pending_consistency_count_;
            } else {
                pending_candidate_id_ = candidate_id;
                pending_consistency_count_ = 1;
            }
            if (pending_consistency_count_ < consistency_required_) {
                ++statistics_.consistency_pending;
                LOG(INFO) << "Loop consistency pending: candidate keyframe "
                          << candidate_id << " count="
                          << pending_consistency_count_ << "/"
                          << consistency_required_;
                break;
            }
            pending_consistency_count_ = 0;

            LOG(INFO) << "Loop accepted: keyframe "
                      << candidate.frame->keyframe_id_ << " <-> "
                      << keyframe->keyframe_id_ << ", BoW score="
                      << result.Score << ", PnP inliers=" << num_inliers;
            backend_->AddLoopConstraint(candidate.frame, keyframe,
                                        T_current_candidate, num_inliers,
                                        fusion_pairs);
            last_loop_keyframe_id_ = keyframe->keyframe_id_;
            has_detected_loop_ = true;
            loop_detected = true;
            ++statistics_.accepted_loops;
            break;
        }
        if (!observed_consistent_candidate) pending_consistency_count_ = 0;
    }

    const DBoW3::EntryId entry_id = database_->add(current.descriptors);
    if (entry_id != keyframes_.size()) {
        LOG(ERROR) << "DBoW3 entry/keyframe index mismatch";
    }
    keyframes_.push_back(std::move(current));
    return loop_detected;
}

bool LoopClosing::RecoverLocalMap(Frame::Ptr frame, SE3& T_c_w,
                                  int& num_inliers) {
    num_inliers = 0;
    if (!enabled_ || !camera_ || keyframes_.empty()) return false;

    std::vector<cv::KeyPoint> current_keypoints;
    cv::Mat current_descriptors;
    orb_->detectAndCompute(frame->left_img_, cv::Mat(), current_keypoints,
                           current_descriptors);
    if (current_descriptors.empty()) return false;

    const cv::Mat K = (cv::Mat_<double>(3, 3) <<
        camera_->fx_, 0.0, camera_->cx_, 0.0, camera_->fy_, camera_->cy_,
        0.0, 0.0, 1.0);
    std::unordered_set<unsigned long> tracked_map_points;
    for (const auto& feature : frame->features_left_) {
        if (!feature) continue;
        const auto map_point = feature->map_point_.lock();
        if (map_point && !map_point->is_outlier_) {
            tracked_map_points.insert(map_point->id_);
        }
    }

    std::vector<std::pair<int, int>> scored_keyframes;
    scored_keyframes.reserve(keyframes_.size());
    for (int index = 0; index < static_cast<int>(keyframes_.size()); ++index) {
        int shared = 0;
        if (!tracked_map_points.empty()) {
            std::unordered_set<unsigned long> counted;
            for (const auto& map_point : keyframes_[index].map_points) {
                if (map_point &&
                    tracked_map_points.count(map_point->id_) != 0 &&
                    counted.insert(map_point->id_).second) {
                    ++shared;
                }
            }
        }
        scored_keyframes.emplace_back(shared, index);
    }
    std::sort(scored_keyframes.begin(), scored_keyframes.end(),
              [](const auto& lhs, const auto& rhs) {
                  if (lhs.first != rhs.first) return lhs.first > rhs.first;
                  return lhs.second > rhs.second;
              });

    std::vector<int> candidate_indices;
    std::unordered_set<int> selected_indices;
    for (const auto& scored : scored_keyframes) {
        if (scored.first <= 0 ||
            candidate_indices.size() >=
                static_cast<std::size_t>(local_max_keyframes_)) {
            break;
        }
        candidate_indices.push_back(scored.second);
        selected_indices.insert(scored.second);
    }
    for (int index = static_cast<int>(keyframes_.size()) - 1;
         index >= 0 && candidate_indices.size() <
                           static_cast<std::size_t>(local_max_keyframes_);
         --index) {
        if (selected_indices.insert(index).second) {
            candidate_indices.push_back(index);
        }
    }

    struct MatchProposal {
        MapPoint::Ptr map_point;
        int image_index = -1;
        float distance = 0.0f;
    };
    std::vector<MatchProposal> proposals;
    for (const int candidate_index : candidate_indices) {
        const auto& candidate = keyframes_[candidate_index];
        const auto matches = MutualRatioMatches(
            candidate.descriptors, current_descriptors, match_ratio_);
        for (const auto& match : matches) {
            const auto& map_point = candidate.map_points[match.queryIdx];
            if (!map_point || map_point->is_outlier_) continue;
            if (!map_point->Pos().allFinite()) continue;
            proposals.push_back({map_point, match.trainIdx, match.distance});
        }
    }
    std::sort(proposals.begin(), proposals.end(),
              [](const MatchProposal& lhs, const MatchProposal& rhs) {
                  return lhs.distance < rhs.distance;
              });

    std::unordered_set<unsigned long> used_map_points;
    std::unordered_set<int> used_image_points;
    std::vector<cv::Point3f> object_points;
    std::vector<cv::Point2f> image_points;
    std::vector<MapPoint::Ptr> map_points;
    for (const auto& proposal : proposals) {
        if (used_map_points.count(proposal.map_point->id_) != 0 ||
            used_image_points.count(proposal.image_index) != 0) {
            continue;
        }
        const Vec3 world_point = proposal.map_point->Pos();
        object_points.emplace_back(world_point.x(), world_point.y(),
                                   world_point.z());
        image_points.push_back(current_keypoints[proposal.image_index].pt);
        map_points.push_back(proposal.map_point);
        used_map_points.insert(proposal.map_point->id_);
        used_image_points.insert(proposal.image_index);
    }
    if (object_points.size() < static_cast<size_t>(local_min_inliers_)) {
        return false;
    }

    cv::Mat rvec, tvec, inliers;
    const bool solved = cv::solvePnPRansac(
        object_points, image_points, K, cv::Mat(), rvec, tvec, false, 200,
        pnp_reprojection_error_, 0.99, inliers, cv::SOLVEPNP_EPNP);
    const int required = std::max(
        local_min_inliers_, static_cast<int>(std::ceil(
            local_min_inlier_ratio_ * object_points.size())));
    if (!solved || inliers.rows < required) return false;

    std::vector<cv::Point3f> inlier_objects;
    std::vector<cv::Point2f> inlier_images;
    std::vector<MapPoint::Ptr> inlier_map_points;
    for (int row = 0; row < inliers.rows; ++row) {
        const int index = inliers.at<int>(row);
        inlier_objects.push_back(object_points[index]);
        inlier_images.push_back(image_points[index]);
        inlier_map_points.push_back(map_points[index]);
    }
    if (!cv::solvePnP(inlier_objects, inlier_images, K, cv::Mat(), rvec,
                      tvec, true, cv::SOLVEPNP_ITERATIVE) ||
        !ValidateRefinedPnP(inlier_objects, inlier_images, K, rvec, tvec,
                            frame->left_img_.size(), pnp_min_grid_cells_,
                            pnp_max_rmse_)) {
        return false;
    }
    const SE3 best_pose = CvPoseToSE3(rvec, tvec);
    if (!best_pose.matrix().allFinite()) return false;
    const auto plane_anchor = map_ ? map_->GetWheelAnchor() : nullptr;
    if (plane_anchor && frame->has_wheel_odometry_ &&
        !WheelOdometryOptions::FromConfig().ConsistentPlanarLoop(
            best_pose * plane_anchor->Pose().inverse(), frame->T_odom_camera_,
            plane_anchor->T_odom_camera_)) {
        return false;
    }

    frame->features_left_.clear();
    frame->features_right_.clear();
    for (size_t i = 0; i < inlier_images.size(); ++i) {
        Feature::Ptr feature(new Feature(
            frame, cv::KeyPoint(inlier_images[i], 7)));
        feature->map_point_ = inlier_map_points[i];
        frame->features_left_.push_back(feature);
    }
    frame->SetPose(best_pose);
    T_c_w = best_pose;
    num_inliers = inliers.rows;
    LOG(INFO) << "Local map recovery found " << inliers.rows
              << " joint ORB/PnP inliers from "
              << candidate_indices.size() << " covisible/recent keyframes";
    return true;
}

bool LoopClosing::Relocalize(Frame::Ptr frame, SE3& T_c_w, int& num_inliers) {
    num_inliers = 0;
    if (!enabled_ || !camera_ || !map_ || !database_ || keyframes_.empty()) {
        return false;
    }

    frame->features_left_.clear();
    frame->features_right_.clear();

    std::vector<cv::KeyPoint> keypoints;
    cv::Mat descriptors;
    orb_->detectAndCompute(frame->left_img_, cv::Mat(), keypoints,
                           descriptors);
    if (descriptors.empty()) {
        LOG_EVERY_N(WARNING, 50) << "Relocalization rejected: no ORB descriptors";
        return false;
    }

    DBoW3::QueryResults results;
    database_->query(descriptors, results, max_candidates_);
    int bow_candidates = 0;
    size_t best_correspondences = 0;
    int best_pnp_inliers = 0;
    int geometry_rejected = 0;
    const cv::Mat K = (cv::Mat_<double>(3, 3) <<
        camera_->fx_, 0.0, camera_->cx_, 0.0, camera_->fy_, camera_->cy_,
        0.0, 0.0, 1.0);
    for (const auto& result : results) {
        if (result.Id >= keyframes_.size() || result.Score < min_bow_score_) {
            continue;
        }
        ++bow_candidates;
        auto& candidate = keyframes_[result.Id];
        const auto matches = MutualRatioMatches(
            candidate.descriptors, descriptors, match_ratio_);

        std::vector<cv::Point3f> object_points;
        std::vector<cv::Point2f> image_points;
        std::vector<MapPoint::Ptr> map_points;
        std::vector<Vec3> world_points;
        std::vector<int> candidate_indices;
        for (const auto& match : matches) {
            const Vec3& local_point = candidate.points3d[match.queryIdx];
            if (!local_point.allFinite()) continue;

            MapPoint::Ptr map_point = candidate.map_points[match.queryIdx];
            const Vec3 world_point = map_point
                ? map_point->Pos()
                : candidate.frame->Pose().inverse() * local_point;
            if (!world_point.allFinite()) continue;
            object_points.emplace_back(world_point.x(), world_point.y(),
                                       world_point.z());
            image_points.push_back(keypoints[match.trainIdx].pt);
            map_points.push_back(map_point);
            world_points.push_back(world_point);
            candidate_indices.push_back(match.queryIdx);
        }
        best_correspondences = std::max(best_correspondences, object_points.size());
        if (object_points.size() < static_cast<size_t>(min_inliers_)) continue;

        cv::Mat rvec, tvec, inliers;
        const bool solved = cv::solvePnPRansac(
            object_points, image_points, K, cv::Mat(), rvec, tvec, false, 200,
            pnp_reprojection_error_, 0.99, inliers, cv::SOLVEPNP_EPNP);
        const int required_inliers = std::max(
            min_inliers_, static_cast<int>(
                std::ceil(min_inlier_ratio_ * object_points.size())));
        best_pnp_inliers = std::max(best_pnp_inliers, inliers.rows);
        if (!solved || inliers.rows < required_inliers) {
            continue;
        }
        num_inliers = inliers.rows;

        std::vector<cv::Point3f> inlier_object_points;
        std::vector<cv::Point2f> inlier_image_points;
        for (int row = 0; row < inliers.rows; ++row) {
            const int index = inliers.at<int>(row);
            inlier_object_points.push_back(object_points[index]);
            inlier_image_points.push_back(image_points[index]);
        }
        if (!cv::solvePnP(inlier_object_points, inlier_image_points, K,
                          cv::Mat(), rvec, tvec, true,
                          cv::SOLVEPNP_ITERATIVE)) {
            ++geometry_rejected;
            continue;
        }

        if (!ValidateRefinedPnP(
                inlier_object_points, inlier_image_points, K, rvec, tvec,
                frame->left_img_.size(), pnp_min_grid_cells_,
                pnp_max_rmse_)) {
            ++geometry_rejected;
            continue;
        }

        cv::Mat rotation;
        cv::Rodrigues(rvec, rotation);
        Mat33 rotation_eigen;
        Vec3 translation_eigen;
        for (int row = 0; row < 3; ++row) {
            translation_eigen[row] = tvec.at<double>(row);
            for (int col = 0; col < 3; ++col) {
                rotation_eigen(row, col) = rotation.at<double>(row, col);
            }
        }
        T_c_w = SE3(SO3(rotation_eigen), translation_eigen);
        const auto plane_anchor = map_->GetWheelAnchor();
        if (plane_anchor && frame->has_wheel_odometry_ &&
            !WheelOdometryOptions::FromConfig().ConsistentPlanarLoop(
                T_c_w * plane_anchor->Pose().inverse(), frame->T_odom_camera_,
                plane_anchor->T_odom_camera_)) {
            ++geometry_rejected;
            continue;
        }
        frame->SetPose(T_c_w);

        std::unordered_set<unsigned long> assigned_map_points;
        for (int row = 0; row < inliers.rows; ++row) {
            const int index = inliers.at<int>(row);
            const cv::Point2f& point = image_points[index];
            MapPoint::Ptr map_point = map_points[index];
            if (!map_point) {
                map_point = MapPoint::CreateNewMappoint();
                map_point->SetPos(world_points[index]);
                const int candidate_index = candidate_indices[index];
                Feature::Ptr candidate_feature(new Feature(
                    candidate.frame, candidate.keypoints[candidate_index]));
                candidate_feature->map_point_ = map_point;
                map_point->AddObservation(candidate_feature);
                candidate.frame->features_left_.push_back(candidate_feature);
                candidate.map_points[candidate_index] = map_point;
                map_->InsertMapPoint(map_point);
            }
            if (!map_point ||
                !assigned_map_points.insert(map_point->id_).second) {
                continue;
            }
            Feature::Ptr feature(new Feature(frame, cv::KeyPoint(point, 7)));
            feature->map_point_ = map_point;
            frame->features_left_.push_back(feature);
        }
        LOG(INFO) << "Relocalized frame " << frame->id_ << " against keyframe "
                  << candidate.frame->keyframe_id_ << " with " << inliers.rows
                  << " PnP inliers";
        return true;
    }
    LOG_EVERY_N(WARNING, 50)
        << "Relocalization rejected: ORB=" << keypoints.size()
        << " bow_candidates=" << bow_candidates
        << " best_3d_matches=" << best_correspondences
        << " best_pnp_inliers=" << best_pnp_inliers
        << " min_inliers=" << min_inliers_
        << " min_ratio=" << min_inlier_ratio_
        << " refinement_or_geometry_rejections=" << geometry_rejected;
    return false;
}

bool LoopClosing::ExtractLoopFeatures(Frame::Ptr frame,
                                      LoopKeyFrame& loop_frame) {
    loop_frame.frame = frame;
    orb_->detectAndCompute(frame->left_img_, cv::Mat(), loop_frame.keypoints,
                           loop_frame.descriptors);
    if (loop_frame.descriptors.empty()) return false;

    std::vector<cv::Point2f> points_left, points_right;
    points_left.reserve(loop_frame.keypoints.size());
    points_right.reserve(loop_frame.keypoints.size());
    for (const auto& keypoint : loop_frame.keypoints) {
        points_left.push_back(keypoint.pt);
        points_right.push_back(keypoint.pt);
    }

    std::vector<uchar> status_lr;
    cv::Mat error_lr;
    cv::calcOpticalFlowPyrLK(
        frame->left_img_, frame->right_img_, points_left, points_right,
        status_lr, error_lr, cv::Size(21, 21), 3,
        cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 30,
                         0.01),
        cv::OPTFLOW_USE_INITIAL_FLOW);

    std::vector<cv::Point2f> points_back = points_left;
    std::vector<uchar> status_rl;
    cv::Mat error_rl;
    cv::calcOpticalFlowPyrLK(
        frame->right_img_, frame->left_img_, points_right, points_back,
        status_rl, error_rl, cv::Size(21, 21), 3,
        cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 30,
                         0.01),
        cv::OPTFLOW_USE_INITIAL_FLOW);

    const double invalid = std::numeric_limits<double>::quiet_NaN();
    loop_frame.points3d.assign(loop_frame.keypoints.size(),
                               Vec3(invalid, invalid, invalid));
    loop_frame.map_points.assign(loop_frame.keypoints.size(), nullptr);
    int valid_depths = 0;
    for (size_t i = 0; i < points_left.size(); ++i) {
        if (!status_lr[i] || !status_rl[i]) continue;
        if (cv::norm(points_left[i] - points_back[i]) > 1.5) continue;
        if (std::abs(points_left[i].y - points_right[i].y) > 1.5) continue;

        const double disparity = points_left[i].x - points_right[i].x;
        if (disparity <= 1.0) continue;
        const double depth = camera_->fx_ * camera_->baseline_ / disparity;
        if (depth <= 0.1 || depth > max_depth_) continue;

        loop_frame.points3d[i] = camera_->pixel2camera(
            Vec2(points_left[i].x, points_left[i].y), depth);
        const auto mapped_feature = FindMappedFeature(frame, points_left[i]);
        if (mapped_feature) loop_frame.map_points[i] = mapped_feature->map_point_.lock();
        ++valid_depths;
    }

    LOG(INFO) << "Loop features for keyframe " << frame->keyframe_id_ << ": "
              << loop_frame.keypoints.size() << " ORB, " << valid_depths
              << " stereo depths";
    return valid_depths >= min_inliers_;
}

Feature::Ptr LoopClosing::FindMappedFeature(Frame::Ptr frame,
                                            const cv::Point2f& point) const {
    Feature::Ptr best;
    float best_distance = 3.0f;
    for (const auto& feature : frame->features_left_) {
        if (!feature || feature->map_point_.expired()) continue;
        const float distance =
            cv::norm(feature->position_.pt - point);
        if (distance < best_distance) {
            best_distance = distance;
            best = feature;
        }
    }
    return best;
}

bool LoopClosing::VerifyCandidate(const LoopKeyFrame& candidate,
                                  const LoopKeyFrame& current,
                                  SE3& T_current_candidate,
                                  int& num_inliers,
                                  std::vector<std::pair<MapPoint::Ptr,
                                                        MapPoint::Ptr>>&
                                      fusion_pairs) const {
    const auto matches = MutualRatioMatches(
        candidate.descriptors, current.descriptors, match_ratio_);

    std::vector<cv::Point3f> object_points;
    std::vector<cv::Point2f> image_points;
    std::vector<std::pair<MapPoint::Ptr, MapPoint::Ptr>> matched_map_points;
    for (const auto& match : matches) {
        const Vec3& point = candidate.points3d[match.queryIdx];
        if (!point.allFinite()) continue;
        object_points.emplace_back(point.x(), point.y(), point.z());
        image_points.push_back(current.keypoints[match.trainIdx].pt);
        matched_map_points.emplace_back(candidate.map_points[match.queryIdx],
                                        current.map_points[match.trainIdx]);
    }
    if (object_points.size() < static_cast<size_t>(min_inliers_)) return false;

    const cv::Mat K = (cv::Mat_<double>(3, 3) <<
        camera_->fx_, 0.0, camera_->cx_, 0.0, camera_->fy_, camera_->cy_,
        0.0, 0.0, 1.0);
    cv::Mat rvec, tvec, inliers;
    const bool solved = cv::solvePnPRansac(
        object_points, image_points, K, cv::Mat(), rvec, tvec, false, 150,
        pnp_reprojection_error_, 0.99, inliers, cv::SOLVEPNP_EPNP);
    num_inliers = solved ? inliers.rows : 0;
    const int required_inliers = std::max(
        min_inliers_, static_cast<int>(
            std::ceil(min_inlier_ratio_ * object_points.size())));
    if (!solved || num_inliers < required_inliers) {
        return false;
    }

    std::vector<cv::Point3f> inlier_object_points;
    std::vector<cv::Point2f> inlier_image_points;
    for (int row = 0; row < inliers.rows; ++row) {
        const int index = inliers.at<int>(row);
        inlier_object_points.push_back(object_points[index]);
        inlier_image_points.push_back(image_points[index]);
        const auto& pair = matched_map_points[index];
        if (pair.first && pair.second && pair.first != pair.second) {
            fusion_pairs.push_back(pair);
        }
    }
    if (!cv::solvePnP(inlier_object_points, inlier_image_points, K, cv::Mat(),
                      rvec, tvec, true, cv::SOLVEPNP_ITERATIVE)) {
        return false;
    }

    if (!ValidateRefinedPnP(inlier_object_points, inlier_image_points, K,
                            rvec, tvec, current.frame->left_img_.size(),
                            pnp_min_grid_cells_, pnp_max_rmse_)) {
        return false;
    }

    cv::Mat rotation;
    cv::Rodrigues(rvec, rotation);
    Mat33 rotation_eigen;
    Vec3 translation_eigen;
    for (int row = 0; row < 3; ++row) {
        translation_eigen[row] = tvec.at<double>(row);
        for (int col = 0; col < 3; ++col) {
            rotation_eigen(row, col) = rotation.at<double>(row, col);
        }
    }
    if (translation_eigen.norm() > 10.0) return false;

    T_current_candidate = SE3(SO3(rotation_eigen), translation_eigen);
    if (current.frame->has_wheel_odometry_ && candidate.frame->has_wheel_odometry_ &&
        !WheelOdometryOptions::FromConfig().ConsistentPlanarLoop(
            T_current_candidate, current.frame->T_odom_camera_,
            candidate.frame->T_odom_camera_)) {
        LOG(WARNING) << "Loop rejected: inconsistent with wheel height/tilt prior";
        return false;
    }
    const SE3 predicted =
        current.frame->Pose() * candidate.frame->Pose().inverse();
    const SE3 consistency_error =
        T_current_candidate * predicted.inverse();
    if (consistency_error.translation().norm() >
            max_motion_translation_error_ ||
        consistency_error.so3().log().norm() >
            max_motion_rotation_error_) {
        return false;
    }
    return true;
}

}  // namespace myslam
