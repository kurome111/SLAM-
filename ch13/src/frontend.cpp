//
// 这里是前端（Frontend）类的实现。前端负责处理每一帧图像，进行特征检测、匹配、位姿估计和关键帧插入等操作。
// 代码中使用了OpenCV进行图像处理，使用g2o进行位姿优化，并与地图（Map）、
// 后端（Backend）和可视化（Viewer）进行交互。
// 前端的主要功能包括：
// 1. 添加新帧（AddFrame）：根据当前状态（初始化、跟踪良好、跟踪较差、丢失）选择不同的处理方式。
// 2. 跟踪（Track）：使用光流法跟踪上一帧的特征点，并进行位姿估计。
// 3. 插入关键帧（InsertKeyframe）：根据跟踪情况和运动量判断是否将当前帧设为关键帧，并进行地图点的三角
// 化和地图更新。
// 4. 特征检测（DetectFeatures）：在当前帧的左图像中检测特征点，并进行网格分布以保证特征点均匀分布。
// 5. 在右图像中查找对应特征点（FindFeaturesIn  Right）：使用光流法在右图像中查找左图像特征点的对应点，并进行一致性检查。
// 6. 三角化新地图点（TriangulateNewPoints）：根据左、右图像的特征点进行三角化，生成新的地图点。
// 7. 位姿估计（EstimateCurrentPose）：使用g2o进行位姿优化，计算当前帧的位姿，并剔除外点。
// 

#include <opencv2/opencv.hpp>

#include <algorithm>
#include <cmath>

#include "myslam/algorithm.h"
#include "myslam/backend.h"
#include "myslam/config.h"
#include "myslam/feature.h"
#include "myslam/frontend.h"
#include "myslam/g2o_types.h"
#include "myslam/keyframe_policy.h"
#include "myslam/loop_closing.h"
#include "myslam/map.h"
#include "myslam/viewer.h"

namespace myslam {

Frontend::Frontend() {
    wheel_options_ = WheelOdometryOptions::FromConfig();
    num_features_ = Config::Get<int>("num_features");
    num_features_init_ = Config::Get<int>("num_features_init");
    num_features_tracking_ = Config::Get<int>("num_features_tracking");
    num_features_tracking_bad_ =
        Config::Get<int>("num_features_tracking_bad");
    num_features_needed_for_keyframe_ =
        Config::Get<int>("num_features_needed_for_keyframe");
    grid_rows_ = std::max(1, Config::Get<int>("frontend.grid_rows"));
    grid_cols_ = std::max(1, Config::Get<int>("frontend.grid_cols"));
    lk_max_error_ = Config::Get<double>("frontend.lk_max_error");
    lk_max_fb_error_ = Config::Get<double>("frontend.lk_max_fb_error");
    stereo_max_y_error_ =
        Config::Get<double>("frontend.stereo_max_y_error");
    stereo_min_disparity_ =
        Config::Get<double>("frontend.stereo_min_disparity");
    stereo_max_depth_ = Config::Get<double>("frontend.stereo_max_depth");
    keyframe_min_interval_ =
        Config::Get<int>("frontend.keyframe_min_interval");
    keyframe_min_translation_ =
        Config::Get<double>("frontend.keyframe_min_translation");
    keyframe_min_rotation_ =
        Config::Get<double>("frontend.keyframe_min_rotation");

    gftt_ = cv::GFTTDetector::create(num_features_ * 3, 0.01, 20);
}

bool Frontend::AddFrame(myslam::Frame::Ptr frame, TrackingResult* result) {
    std::unique_lock<std::mutex> map_update_lock(map_->UpdateMutex());
    // BA and loop closure optimize keyframes and landmarks, but not the last
    // ordinary frame. Bring that frame into the same map before projecting
    // landmarks for LK or applying the relative-motion prediction.
    if (last_frame_ && last_keyframe_ && !last_frame_->is_keyframe_) {
        last_frame_->SetPose(last_frame_relative_pose_ * last_keyframe_->Pose());
    }
    current_frame_ = frame;
    ++statistics_.frames;

    switch (status_) {
        case FrontendStatus::INITING:
            StereoInit();
            break;
        case FrontendStatus::TRACKING_GOOD:
        case FrontendStatus::TRACKING_BAD:
            Track();
            break;
        case FrontendStatus::LOST:
            Reset();
            break;
    }

    // Capture the relative pose before the backend can move the reference.
    // Reading these separately after releasing UpdateMutex mixes BA epochs.
    const SE3 pose = current_frame_->Pose();
    last_frame_relative_pose_ = last_keyframe_
        ? pose * last_keyframe_->Pose().inverse() : pose;
    if (result) {
        result->reference_keyframe = last_keyframe_;
        result->pose = pose;
        result->T_frame_reference = last_frame_relative_pose_;
    }
    last_frame_ = current_frame_;
    return true;
}

bool Frontend::WheelPosePrior(SE3& pose) const {
    if (!wheel_options_.enabled || !current_frame_->has_wheel_odometry_) return false;
    const auto reference = last_keyframe_ && last_keyframe_->has_wheel_odometry_
        ? last_keyframe_ : last_frame_;
    if (!reference || !reference->has_wheel_odometry_) return false;
    pose = current_frame_->T_odom_camera_.inverse() * reference->T_odom_camera_ *
        reference->Pose();
    return pose.matrix().allFinite();
}

bool Frontend::Track() {
    SE3 wheel_prior;
    if (WheelPosePrior(wheel_prior)) {
        current_frame_->SetPose(wheel_prior);
    } else if (last_frame_) {
        current_frame_->SetPose(relative_motion_ * last_frame_->Pose());
    }

    const int num_track_last = TrackLastFrame();
    tracking_inliers_ = EstimateCurrentPose();

    if (!relocalization_pending_ &&
        tracking_inliers_ <= num_features_tracking_ && loop_closing_ &&
        loop_closing_->IsRelocalizationEnabled()) {
        ++statistics_.local_recovery_attempts;
        const int original_inliers = tracking_inliers_;
        const SE3 original_pose = current_frame_->Pose();
        const auto original_features = current_frame_->features_left_;
        SE3 recovered_pose;
        int recovered_inliers = 0;
        if (loop_closing_->RecoverLocalMap(current_frame_, recovered_pose,
                                           recovered_inliers)) {
            current_frame_->SetPose(recovered_pose);
            const int refined_inliers = EstimateCurrentPose();
            if (refined_inliers > original_inliers) {
                tracking_inliers_ = refined_inliers;
                ++statistics_.local_recovery_successes;
            } else {
                current_frame_->SetPose(original_pose);
                current_frame_->features_left_ = original_features;
                tracking_inliers_ = original_inliers;
            }
        }
    }

    const auto plane_anchor = map_->GetWheelAnchor();
    if (wheel_options_.enabled && wheel_options_.planar && plane_anchor &&
        current_frame_->has_wheel_odometry_ &&
        !wheel_options_.ConsistentPlanarLoop(
            current_frame_->Pose() * plane_anchor->Pose().inverse(),
            current_frame_->T_odom_camera_, plane_anchor->T_odom_camera_)) {
        LOG(WARNING) << "Tracking rejected: inconsistent with wheel height/tilt prior";
        tracking_inliers_ = 0;
    }
    if (tracking_inliers_ > num_features_tracking_) {
        // tracking good
        status_ = FrontendStatus::TRACKING_GOOD;
    } else if (tracking_inliers_ > num_features_tracking_bad_) {
        // tracking bad
        status_ = FrontendStatus::TRACKING_BAD;
    } else {
        // lost
        status_ = FrontendStatus::LOST;
    }

    if (relocalization_pending_) {
        relocalization_pending_ = false;
        if (status_ == FrontendStatus::LOST) {
            status_ = FrontendStatus::LOST;
            relative_motion_ = SE3();
            LOG(WARNING) << "Relocalization rejected: next frame retained only "
                         << tracking_inliers_ << " inliers from "
                         << num_track_last << " LK tracks";
            ++statistics_.relocalization_rejected;
            if (viewer_) viewer_->AddCurrentFrame(current_frame_);
            return false;
        }
        LOG(INFO) << "Relocalization confirmed by frame "
                  << current_frame_->id_ << " with " << tracking_inliers_
                  << " inliers";
        ++statistics_.relocalization_confirmed;
    }

    if (status_ != FrontendStatus::LOST) {
        InsertKeyframe();
        relative_motion_ =
            current_frame_->Pose() * last_frame_->Pose().inverse();
    } else {
        ++statistics_.tracking_lost;
        LOG(WARNING) << "Tracking lost with " << tracking_inliers_
                     << " inliers; trying ORB relocalization";
    }

    if (viewer_) viewer_->AddCurrentFrame(current_frame_);
    return true;
}

bool Frontend::InsertKeyframe() {
    if (last_keyframe_) {
        const unsigned long frame_gap =
            current_frame_->id_ - last_keyframe_->id_;
        const SE3 motion =
            current_frame_->Pose() * last_keyframe_->Pose().inverse();
        const double translation = motion.translation().norm();
        const double rotation = motion.so3().log().norm();
        const bool emergency = NeedsEmergencyKeyframe(
            frame_gap, tracking_inliers_, num_features_tracking_,
            num_features_tracking_bad_, translation, rotation,
            keyframe_min_translation_, keyframe_min_rotation_);
        if (frame_gap < static_cast<unsigned long>(keyframe_min_interval_) &&
            !emergency) {
            return false;
        }
        const bool weak_tracking =
            tracking_inliers_ < num_features_needed_for_keyframe_;
        const bool enough_motion =
            translation >= keyframe_min_translation_ ||
            rotation >= keyframe_min_rotation_;
        if (!weak_tracking && !enough_motion) return false;
        if (emergency && frame_gap < static_cast<unsigned long>(keyframe_min_interval_)) {
            LOG(WARNING) << "Early keyframe: frame=" << current_frame_->id_
                         << " gap=" << frame_gap << " inliers=" << tracking_inliers_
                         << " motion_m=" << translation << " motion_rad=" << rotation;
        }
    }

    // current frame is a new keyframe
    current_frame_->SetKeyFrame();
    // Register current observations before an old active keyframe is removed.
    SetObservationsForKeyFrame();
    map_->InsertKeyFrame(current_frame_);

    LOG(INFO) << "Set frame " << current_frame_->id_ << " as keyframe "
              << current_frame_->keyframe_id_;

    DetectFeatures();  // detect new features

    // track in right image
    FindFeaturesInRight();
    // triangulate map points
    TriangulateNewPoints();
    map_->CleanMap();
    if (loop_closing_) loop_closing_->AddKeyFrame(current_frame_);
    // update backend because we have a new keyframe
    backend_->UpdateMap();

    if (viewer_) viewer_->UpdateMap();

    last_keyframe_ = current_frame_;

    return true;
}

void Frontend::SetObservationsForKeyFrame() {
    for (auto &feat : current_frame_->features_left_) {
        auto mp = feat->map_point_.lock();
        if (mp) mp->AddObservation(feat);
    }
}

int Frontend::TriangulateNewPoints() {
    std::vector<SE3> poses{camera_left_->pose(), camera_right_->pose()};
    SE3 current_pose_Twc = current_frame_->Pose().inverse();
    int cnt_triangulated_pts = 0;
    for (size_t i = 0; i < current_frame_->features_left_.size(); ++i) {
        if (current_frame_->features_left_[i]->map_point_.expired() &&
            current_frame_->features_right_[i] != nullptr) {
            // 左图的特征点未关联地图点且存在右图匹配点，尝试三角化
            std::vector<Vec3> points{
                camera_left_->pixel2camera(
                    Vec2(current_frame_->features_left_[i]->position_.pt.x,
                         current_frame_->features_left_[i]->position_.pt.y)),
                camera_right_->pixel2camera(
                    Vec2(current_frame_->features_right_[i]->position_.pt.x,
                         current_frame_->features_right_[i]->position_.pt.y))};
            Vec3 pworld = Vec3::Zero();

            if (triangulation(poses, points, pworld) && pworld[2] > 0) {
                auto new_map_point = MapPoint::CreateNewMappoint();
                pworld = current_pose_Twc * pworld;
                new_map_point->SetPos(pworld);
                new_map_point->AddObservation(
                    current_frame_->features_left_[i]);
                new_map_point->AddObservation(
                    current_frame_->features_right_[i]);

                current_frame_->features_left_[i]->map_point_ = new_map_point;
                current_frame_->features_right_[i]->map_point_ = new_map_point;
                map_->InsertMapPoint(new_map_point);
                cnt_triangulated_pts++;
            }
        }
    }
    LOG(INFO) << "new landmarks: " << cnt_triangulated_pts;
    return cnt_triangulated_pts;
}

int Frontend::EstimateCurrentPose() {
    // setup g2o
    typedef g2o::BlockSolver_6_3 BlockSolverType;
    typedef g2o::LinearSolverDense<BlockSolverType::PoseMatrixType>
        LinearSolverType;
    auto solver = new g2o::OptimizationAlgorithmLevenberg(
        g2o::make_unique<BlockSolverType>(
            g2o::make_unique<LinearSolverType>()));
    g2o::SparseOptimizer optimizer;
    optimizer.setAlgorithm(solver);

    // vertex
    VertexPose *vertex_pose = new VertexPose();  // camera vertex_pose
    vertex_pose->setId(0);
    vertex_pose->setEstimate(current_frame_->Pose());
    optimizer.addVertex(vertex_pose);

    // K
    Mat33 K = camera_left_->K();

    // edges
    int index = 1;
    std::vector<EdgeProjectionPoseOnly *> edges;
    std::vector<Feature::Ptr> features;
    SE3 wheel_prior;
    if (WheelPosePrior(wheel_prior)) {
        auto* edge = new EdgePosePrior;
        edge->setId(index++);
        edge->setVertex(0, vertex_pose);
        edge->setMeasurement(wheel_prior);
        edge->setInformation(wheel_options_.Information(current_frame_->T_odom_camera_));
        optimizer.addEdge(edge);
    }
    const auto wheel_anchor = map_->GetWheelAnchor();
    if (wheel_options_.enabled && wheel_options_.planar && wheel_anchor &&
        current_frame_->has_wheel_odometry_) {
        auto* edge = new EdgePosePrior;
        edge->setId(index++);
        edge->setVertex(0, vertex_pose);
        edge->setMeasurement(current_frame_->T_odom_camera_.inverse() *
            wheel_anchor->T_odom_camera_ * wheel_anchor->Pose());
        edge->setInformation(wheel_options_.PlanarInformation(current_frame_->T_odom_camera_));
        optimizer.addEdge(edge);
    }
    for (size_t i = 0; i < current_frame_->features_left_.size(); ++i) {
        auto mp = current_frame_->features_left_[i]->map_point_.lock();
        if (mp) {
            features.push_back(current_frame_->features_left_[i]);
            EdgeProjectionPoseOnly *edge =
                new EdgeProjectionPoseOnly(mp->Pos(), K);
            edge->setId(index);
            edge->setVertex(0, vertex_pose);
            edge->setMeasurement(
                toVec2(current_frame_->features_left_[i]->position_.pt));
            edge->setInformation(Eigen::Matrix2d::Identity());
            edge->setRobustKernel(new g2o::RobustKernelHuber);
            edges.push_back(edge);
            optimizer.addEdge(edge);
            index++;
        }
    }

    // estimate the Pose the determine the outliers
    const double chi2_th = 5.991;
    int cnt_outlier = 0;
    for (int iteration = 0; iteration < 4; ++iteration) {
        vertex_pose->setEstimate(current_frame_->Pose());
        optimizer.initializeOptimization();
        optimizer.optimize(10);
        cnt_outlier = 0;

        // count the outliers
        for (size_t i = 0; i < edges.size(); ++i) {
            auto e = edges[i];
            if (features[i]->is_outlier_) {
                e->computeError();
            }
            if (e->chi2() > chi2_th) {
                features[i]->is_outlier_ = true;
                e->setLevel(1);
                cnt_outlier++;
            } else {
                features[i]->is_outlier_ = false;
                e->setLevel(0);
            };

            if (iteration == 2) {
                e->setRobustKernel(nullptr);
            }
        }
    }

    LOG(INFO) << "Outlier/Inlier in pose estimating: " << cnt_outlier << "/"
              << features.size() - cnt_outlier;
    // Set pose and outlier
    current_frame_->SetPose(vertex_pose->estimate());

    LOG(INFO) << "Current Pose = \n" << current_frame_->Pose().matrix();

    for (auto &feat : features) {
        if (feat->is_outlier_) {
            feat->map_point_.reset();
            feat->is_outlier_ = false;  // maybe we can still use it in future
        }
    }
    return features.size() - cnt_outlier;
}

int Frontend::TrackLastFrame() {
    // Track forward and back so points that only look plausible in one
    // direction cannot enter pose-only BA.
    std::vector<cv::Point2f> kps_last, kps_current;
    for (auto &kp : last_frame_->features_left_) {
        if (kp->map_point_.lock()) {
            // use project point
            auto mp = kp->map_point_.lock();
            auto px =
                camera_left_->world2pixel(mp->Pos(), current_frame_->Pose());
            kps_last.push_back(kp->position_.pt);
            kps_current.push_back(cv::Point2f(px[0], px[1]));
        } else {
            kps_last.push_back(kp->position_.pt);
            kps_current.push_back(kp->position_.pt);
        }
    }

    if (kps_last.empty()) return 0;

    std::vector<uchar> status;
    Mat error;
    cv::calcOpticalFlowPyrLK(
        last_frame_->left_img_, current_frame_->left_img_, kps_last,
        kps_current, status, error, cv::Size(11, 11), 3,
        cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 30,
                         0.01),
        cv::OPTFLOW_USE_INITIAL_FLOW);

    std::vector<cv::Point2f> kps_back = kps_last;
    std::vector<uchar> status_back;
    Mat error_back;
    cv::calcOpticalFlowPyrLK(
        current_frame_->left_img_, last_frame_->left_img_, kps_current,
        kps_back, status_back, error_back, cv::Size(11, 11), 3,
        cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 30,
                         0.01),
        cv::OPTFLOW_USE_INITIAL_FLOW);

    int num_good_pts = 0;
    const float border = 1.0f;
    const cv::Rect2f image_bounds(
        border, border, current_frame_->left_img_.cols - 2.0f * border,
        current_frame_->left_img_.rows - 2.0f * border);

    for (size_t i = 0; i < status.size(); ++i) {
        const float forward_error = error.at<float>(static_cast<int>(i));
        const float backward_error =
            error_back.at<float>(static_cast<int>(i));
        const bool consistent = status[i] && status_back[i] &&
            std::isfinite(kps_current[i].x) &&
            std::isfinite(kps_current[i].y) &&
            image_bounds.contains(kps_current[i]) &&
            forward_error <= lk_max_error_ &&
            backward_error <= lk_max_error_ &&
            cv::norm(kps_last[i] - kps_back[i]) <= lk_max_fb_error_;
        if (consistent) {
            cv::KeyPoint kp(kps_current[i], 7);
            Feature::Ptr feature(new Feature(current_frame_, kp));
            feature->map_point_ = last_frame_->features_left_[i]->map_point_;
            current_frame_->features_left_.push_back(feature);
            num_good_pts++;
        }
    }

    LOG(INFO) << "Find " << num_good_pts << " in the last image.";
    return num_good_pts;
}

bool Frontend::StereoInit() {
    DetectFeatures();
    int num_coor_features = FindFeaturesInRight();
    if (num_coor_features < num_features_init_) {
        LOG_EVERY_N(WARNING, 50)
            << "Stereo initialization waiting: detected="
            << current_frame_->features_left_.size()
            << ", stereo_matches=" << num_coor_features
            << ", required=" << num_features_init_
            << ". Check camera view, texture and stereo calibration.";
        return false;
    }

    bool build_map_success = BuildInitMap();
    if (build_map_success) {
        status_ = FrontendStatus::TRACKING_GOOD;
        last_keyframe_ = current_frame_;
        if (viewer_) {
            viewer_->AddCurrentFrame(current_frame_);
            viewer_->UpdateMap();
        }
        return true;
    }
    return false;
}

int Frontend::DetectFeatures() {
    cv::Mat mask(current_frame_->left_img_.size(), CV_8UC1, 255);
    for (auto &feat : current_frame_->features_left_) {
        cv::rectangle(mask, feat->position_.pt - cv::Point2f(10, 10),
                      feat->position_.pt + cv::Point2f(10, 10), 0, cv::FILLED);
    }

    std::vector<cv::KeyPoint> keypoints;
    gftt_->detect(current_frame_->left_img_, keypoints, mask);

    const int cell_count = grid_rows_ * grid_cols_;
    const int quota_per_cell =
        (num_features_ + cell_count - 1) / cell_count;
    const float cell_width =
        static_cast<float>(current_frame_->left_img_.cols) / grid_cols_;
    const float cell_height =
        static_cast<float>(current_frame_->left_img_.rows) / grid_rows_;
    std::vector<int> cell_counts(cell_count, 0);
    std::vector<bool> selected(keypoints.size(), false);
    std::vector<cv::KeyPoint> distributed;
    distributed.reserve(num_features_);

    for (size_t i = 0;
         i < keypoints.size() &&
         distributed.size() < static_cast<size_t>(num_features_);
         ++i) {
        const auto& kp = keypoints[i];
        const int col = std::min(
            grid_cols_ - 1, std::max(0, static_cast<int>(kp.pt.x / cell_width)));
        const int row = std::min(
            grid_rows_ - 1, std::max(0, static_cast<int>(kp.pt.y / cell_height)));
        const int cell = row * grid_cols_ + col;
        if (cell_counts[cell] >= quota_per_cell) continue;
        distributed.push_back(kp);
        selected[i] = true;
        ++cell_counts[cell];
    }

    // Fill unused quotas from the strongest remaining corners.
    for (size_t i = 0;
         i < keypoints.size() &&
         distributed.size() < static_cast<size_t>(num_features_);
         ++i) {
        if (!selected[i]) distributed.push_back(keypoints[i]);
    }

    for (const auto& kp : distributed) {
        current_frame_->features_left_.push_back(
            Feature::Ptr(new Feature(current_frame_, kp)));
    }

    LOG(INFO) << "Detect " << distributed.size()
              << " grid-distributed new features";
    return static_cast<int>(distributed.size());
}

int Frontend::FindFeaturesInRight() {
    // Rectified stereo matching with a backward consistency check.
    std::vector<cv::Point2f> kps_left, kps_right;
    for (auto &kp : current_frame_->features_left_) {
        kps_left.push_back(kp->position_.pt);
        auto mp = kp->map_point_.lock();
        if (mp) {
            // use projected points as initial guess
            auto px =
                camera_right_->world2pixel(mp->Pos(), current_frame_->Pose());
            kps_right.push_back(cv::Point2f(px[0], px[1]));
        } else {
            // use same pixel in left iamge
            kps_right.push_back(kp->position_.pt);
        }
    }

    if (kps_left.empty()) {
        current_frame_->features_right_.clear();
        return 0;
    }

    std::vector<uchar> status;
    Mat error;
    cv::calcOpticalFlowPyrLK(
        current_frame_->left_img_, current_frame_->right_img_, kps_left,
        kps_right, status, error, cv::Size(11, 11), 3,
        cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 30,
                         0.01),
        cv::OPTFLOW_USE_INITIAL_FLOW);

    std::vector<cv::Point2f> kps_back = kps_left;
    std::vector<uchar> status_back;
    Mat error_back;
    cv::calcOpticalFlowPyrLK(
        current_frame_->right_img_, current_frame_->left_img_, kps_right,
        kps_back, status_back, error_back, cv::Size(11, 11), 3,
        cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 30,
                         0.01),
        cv::OPTFLOW_USE_INITIAL_FLOW);

    int num_good_pts = 0;
    const float border = 1.0f;
    const cv::Rect2f image_bounds(
        border, border, current_frame_->right_img_.cols - 2.0f * border,
        current_frame_->right_img_.rows - 2.0f * border);
    for (size_t i = 0; i < status.size(); ++i) {
        const double disparity = kps_left[i].x - kps_right[i].x;
        const double depth = disparity > 0.0
            ? camera_left_->fx_ * camera_left_->baseline_ / disparity
            : -1.0;
        const float forward_error = error.at<float>(static_cast<int>(i));
        const float backward_error =
            error_back.at<float>(static_cast<int>(i));
        const bool consistent = status[i] && status_back[i] &&
            std::isfinite(kps_right[i].x) && std::isfinite(kps_right[i].y) &&
            image_bounds.contains(kps_right[i]) &&
            forward_error <= lk_max_error_ &&
            backward_error <= lk_max_error_ &&
            cv::norm(kps_left[i] - kps_back[i]) <= lk_max_fb_error_ &&
            std::abs(kps_left[i].y - kps_right[i].y) <=
                stereo_max_y_error_ &&
            disparity >= stereo_min_disparity_ && depth >= 0.1 &&
            depth <= stereo_max_depth_;
        if (consistent) {
            cv::KeyPoint kp(kps_right[i], 7);
            Feature::Ptr feat(new Feature(current_frame_, kp));
            feat->is_on_left_image_ = false;
            const auto map_point =
                current_frame_->features_left_[i]->map_point_.lock();
            if (map_point) {
                feat->map_point_ = map_point;
                map_point->AddObservation(feat);
            }
            current_frame_->features_right_.push_back(feat);
            num_good_pts++;
        } else {
            current_frame_->features_right_.push_back(nullptr);
        }
    }
    LOG(INFO) << "Find " << num_good_pts << " in the right image.";
    return num_good_pts;
}

bool Frontend::BuildInitMap() {
    std::vector<SE3> poses{camera_left_->pose(), camera_right_->pose()};
    std::vector<std::pair<size_t, Vec3>> triangulated_points;
    for (size_t i = 0; i < current_frame_->features_left_.size(); ++i) {
        if (current_frame_->features_right_[i] == nullptr) continue;
        // create map point from triangulation
        std::vector<Vec3> points{
            camera_left_->pixel2camera(
                Vec2(current_frame_->features_left_[i]->position_.pt.x,
                     current_frame_->features_left_[i]->position_.pt.y)),
            camera_right_->pixel2camera(
                Vec2(current_frame_->features_right_[i]->position_.pt.x,
                     current_frame_->features_right_[i]->position_.pt.y))};
        Vec3 pworld = Vec3::Zero();

        if (triangulation(poses, points, pworld) && pworld[2] > 0) {
            triangulated_points.emplace_back(i, pworld);
        }
    }

    if (triangulated_points.size() <
        static_cast<size_t>(num_features_init_)) {
        LOG(INFO) << "Stereo initialization rejected: only "
                  << triangulated_points.size() << " valid landmarks";
        return false;
    }

    const SE3 Twc = current_frame_->Pose().inverse();
    for (const auto& item : triangulated_points) {
            const size_t i = item.first;
            auto new_map_point = MapPoint::CreateNewMappoint();
            new_map_point->SetPos(Twc * item.second);
            new_map_point->AddObservation(current_frame_->features_left_[i]);
            new_map_point->AddObservation(current_frame_->features_right_[i]);
            current_frame_->features_left_[i]->map_point_ = new_map_point;
            current_frame_->features_right_[i]->map_point_ = new_map_point;
            map_->InsertMapPoint(new_map_point);
    }
    current_frame_->SetKeyFrame();
    map_->InsertKeyFrame(current_frame_);
    if (loop_closing_) loop_closing_->AddKeyFrame(current_frame_);
    backend_->UpdateMap();

    LOG(INFO) << "Initial map created with " << triangulated_points.size()
              << " map points";

    return true;
}

bool Frontend::Reset() {
    const SE3 restart_pose = last_frame_ ? last_frame_->Pose() : SE3();
    current_frame_->SetPose(restart_pose);
    current_frame_->features_left_.clear();
    current_frame_->features_right_.clear();
    relative_motion_ = SE3();
    relocalization_pending_ = false;
    if (loop_closing_ && loop_closing_->IsRelocalizationEnabled()) {
        ++statistics_.relocalization_attempts;
        SE3 relocalized_pose;
        int inliers = 0;
        if (loop_closing_->Relocalize(current_frame_, relocalized_pose,
                                      inliers)) {
            current_frame_->SetPose(relocalized_pose);
            status_ = FrontendStatus::TRACKING_BAD;
            tracking_inliers_ = inliers;
            relocalization_pending_ = true;
            ++statistics_.relocalization_hypotheses;
            if (viewer_) {
                viewer_->AddCurrentFrame(current_frame_);
            }
            LOG(INFO) << "Relocalization hypothesis from frame "
                      << current_frame_->id_ << " with " << inliers
                      << " inliers; waiting for next-frame confirmation";
            return true;
        }
    }

    // Once a map exists, stereo reinitialization would create a second local
    // coordinate frame while the old keyframes remain in the map. That
    // produces a discontinuous trajectory and corrupts later BA/loop edges.
    // Keep tracking lost and let the next frames try ORB relocalization.
    if (map_ && !map_->GetAllKeyFrames().empty()) {
        status_ = FrontendStatus::LOST;
        LOG_EVERY_N(WARNING, 50)
            << "Relocalization still unavailable; keeping the existing map "
               "and waiting for a later frame";
        return false;
    }

    status_ = FrontendStatus::INITING;
    const bool initialized = StereoInit();
    if (!initialized) status_ = FrontendStatus::INITING;
    return initialized;
}

}  // namespace myslam
