//
// 这里是后端（Backend）类的实现。后端负责对关键帧和路标点进行优化，使用g2o库进行非线性优化。
// 它运行在一个独立的线程中，等待前端（Frontend）触发地图更新，然后对激活的关键帧和路标点进行优化。
// 代码中使用了C++14标准，使用了智能指针、线程、互斥锁和条件变量等现代C++特性来实现线程安全和资源管理
// 
//

#include "myslam/backend.h"
#include "myslam/algorithm.h"
#include "myslam/config.h"
#include "myslam/feature.h"
#include "myslam/g2o_types.h"
#include "myslam/map.h"
#include "myslam/mappoint.h"

#include <algorithm>
#include <chrono>
#include <iomanip>
#include <opencv2/core/utils/filesystem.hpp>

#include <g2o/types/slam3d/edge_se3.h>
#include <g2o/types/slam3d/vertex_se3.h>

namespace myslam {

namespace {
class EdgeGraphPosePrior : public g2o::BaseUnaryEdge<6, SE3, g2o::VertexSE3> {
 public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    void computeError() override {
        const auto& Twc = static_cast<const g2o::VertexSE3*>(_vertices[0])->estimate();
        const SE3 pose(SO3(Twc.rotation()), Twc.translation());
        _error = (pose.inverse() * _measurement.inverse()).log();
    }
    bool read(std::istream&) override { return false; }
    bool write(std::ostream&) const override { return false; }
};
}  // namespace

Backend::Backend() {
    wheel_options_ = WheelOdometryOptions::FromConfig();
    run_global_ba_ = Config::Get<int>("backend.run_global_ba") != 0;
    global_ba_max_keyframes_ =
        Config::Get<int>("backend.global_ba_max_keyframes");
    pose_graph_huber_delta_ =
        Config::Get<double>("backend.pose_graph_huber_delta");
    backend_running_.store(true);
    backend_thread_ = std::thread(std::bind(&Backend::BackendLoop, this));
}

void Backend::UpdateMap() {
    std::unique_lock<std::mutex> lock(data_mutex_);
    local_update_pending_ = true;
    map_update_.notify_one();
}

void Backend::AddLoopConstraint(
    Frame::Ptr candidate, Frame::Ptr current, const SE3& T_current_candidate,
    int num_inliers,
    const std::vector<std::pair<MapPoint::Ptr, MapPoint::Ptr>>& fusion_pairs) {
    PoseGraphConstraint constraint;
    constraint.from_id = candidate->keyframe_id_;
    constraint.to_id = current->keyframe_id_;
    // g2o EdgeSE3 with Twc vertices expects T_from_to. PnP returns
    // T_current_candidate, so the measurement is its inverse.
    constraint.measurement = T_current_candidate.inverse();
    constraint.information = Mat66::Identity() * std::max(50.0, std::min(300.0,
                                      5.0 * num_inliers));
    constraint.is_loop = true;
    constraint.fusion_pairs = fusion_pairs;

    std::unique_lock<std::mutex> lock(data_mutex_);
    loop_constraints_.push_back(constraint);
    global_update_pending_ = true;
    map_update_.notify_one();
}

void Backend::Stop() {
    {
        std::unique_lock<std::mutex> lock(data_mutex_);
        backend_running_.store(false);
        map_update_.notify_one();
    }
    backend_thread_.join();
}

void Backend::BackendLoop() {
    while (true) {
        std::unique_lock<std::mutex> lock(data_mutex_);
        map_update_.wait(lock, [this] {
            return !backend_running_.load() || local_update_pending_ ||
                   global_update_pending_;
        });

        if (!backend_running_.load() && !local_update_pending_ &&
            !global_update_pending_) {
            break;
        }

        const bool run_global = global_update_pending_;
        global_update_pending_ = false;
        local_update_pending_ = false;
        lock.unlock();

        std::unique_lock<std::mutex> map_update_lock(map_->UpdateMutex());
        if (run_global) {
            GlobalPoseGraphOptimization();
        } else {
            Map::KeyframesType active_kfs = map_->GetActiveKeyFrames();
            Map::LandmarksType active_landmarks = map_->GetActiveMapPoints();
            Optimize(active_kfs, active_landmarks);
        }
    }
}

void Backend::BuildOdometryConstraints(
    const Map::KeyframesType& keyframes) {
    std::vector<Frame::Ptr> ordered;
    ordered.reserve(keyframes.size());
    for (const auto& item : keyframes) ordered.push_back(item.second);
    std::sort(ordered.begin(), ordered.end(),
              [](const Frame::Ptr& lhs, const Frame::Ptr& rhs) {
                  return lhs->keyframe_id_ < rhs->keyframe_id_;
              });

    for (size_t index = 1; index < ordered.size(); ++index) {
        const auto& from = ordered[index - 1];
        const auto& to = ordered[index];
        const auto pair = std::make_pair(from->keyframe_id_,
                                         to->keyframe_id_);
        if (odometry_pairs_.count(pair) != 0) continue;

        const SE3 Twc_from = from->Pose().inverse();
        const SE3 Twc_to = to->Pose().inverse();
        PoseGraphConstraint constraint;
        constraint.from_id = pair.first;
        constraint.to_id = pair.second;
        if (wheel_options_.enabled) {
            if (!from->has_wheel_odometry_ || !to->has_wheel_odometry_) {
                LOG(WARNING) << "Missing wheel metadata for pose graph edge "
                             << pair.first << " -> " << pair.second;
                continue;
            }
            constraint.measurement = from->T_odom_camera_.inverse() * to->T_odom_camera_;
            constraint.information = wheel_options_.Information(to->T_odom_camera_);
        } else {
            constraint.measurement = Twc_from.inverse() * Twc_to;
            constraint.information = Mat66::Identity() * 100.0;
        }
        odometry_constraints_.push_back(constraint);
        odometry_pairs_.insert(pair);
    }
}

void Backend::GlobalPoseGraphOptimization() {
    const auto started = std::chrono::steady_clock::now();
    Map::KeyframesType keyframes = map_->GetAllKeyFrames();
    if (keyframes.size() < 2) return;

    std::vector<PoseGraphConstraint> constraints;
    {
        std::unique_lock<std::mutex> lock(data_mutex_);
        BuildOdometryConstraints(keyframes);
        constraints = odometry_constraints_;
        constraints.insert(constraints.end(), loop_constraints_.begin(),
                           loop_constraints_.end());
    }

    typedef g2o::BlockSolver<g2o::BlockSolverTraits<6, 6>> BlockSolverType;
    typedef g2o::LinearSolverCSparse<BlockSolverType::PoseMatrixType>
        LinearSolverType;
    auto solver = new g2o::OptimizationAlgorithmLevenberg(
        g2o::make_unique<BlockSolverType>(
            g2o::make_unique<LinearSolverType>()));
    g2o::SparseOptimizer optimizer;
    optimizer.setAlgorithm(solver);

    std::vector<unsigned long> ordered_ids;
    std::map<unsigned long, g2o::VertexSE3*> vertices;
    std::map<unsigned long, SE3> old_tcw;
    for (const auto& item : keyframes) ordered_ids.push_back(item.first);
    std::sort(ordered_ids.begin(), ordered_ids.end());

    for (const auto id : ordered_ids) {
        const SE3 Tcw = keyframes.at(id)->Pose();
        old_tcw[id] = Tcw;
        Eigen::Isometry3d Twc = Eigen::Isometry3d::Identity();
        Twc.matrix() = Tcw.inverse().matrix();

        auto* vertex = new g2o::VertexSE3;
        vertex->setId(static_cast<int>(id));
        vertex->setEstimate(Twc);
        if (id == ordered_ids.front()) vertex->setFixed(true);
        optimizer.addVertex(vertex);
        vertices[id] = vertex;
    }

    int edge_id = 0;
    for (const auto& constraint : constraints) {
        if (vertices.count(constraint.from_id) == 0 ||
            vertices.count(constraint.to_id) == 0) {
            continue;
        }
        auto* edge = new g2o::EdgeSE3;
        edge->setId(edge_id++);
        edge->setVertex(0, vertices.at(constraint.from_id));
        edge->setVertex(1, vertices.at(constraint.to_id));
        Eigen::Isometry3d measurement = Eigen::Isometry3d::Identity();
        measurement.matrix() = constraint.measurement.matrix();
        edge->setMeasurement(measurement);
        edge->setInformation(constraint.information);
        if (constraint.is_loop) {
            auto* kernel = new g2o::RobustKernelHuber;
            kernel->setDelta(pose_graph_huber_delta_);
            edge->setRobustKernel(kernel);
        }
        optimizer.addEdge(edge);
    }

    const auto wheel_anchor = map_->GetWheelAnchor();
    if (wheel_options_.enabled && wheel_options_.planar && wheel_anchor) {
        for (const auto& item : keyframes) {
            if (!item.second->has_wheel_odometry_) continue;
            auto* edge = new EdgeGraphPosePrior;
            edge->setId(edge_id++);
            edge->setVertex(0, vertices.at(item.first));
            edge->setMeasurement(item.second->T_odom_camera_.inverse() *
                wheel_anchor->T_odom_camera_ * wheel_anchor->Pose());
            edge->setInformation(wheel_options_.PlanarInformation(item.second->T_odom_camera_));
            optimizer.addEdge(edge);
        }
    }

    optimizer.initializeOptimization();
    optimizer.computeActiveErrors();
    const double cost_before = optimizer.activeRobustChi2();
    const int iterations = optimizer.optimize(30);
    optimizer.computeActiveErrors();
    const double cost_after = optimizer.activeRobustChi2();

    std::map<unsigned long, SE3> new_tcw;
    for (const auto id : ordered_ids) {
        const Eigen::Isometry3d Twc = vertices.at(id)->estimate();
        const SE3 Twc_sophus(SO3(Twc.rotation()), Twc.translation());
        new_tcw[id] = Twc_sophus.inverse();
        keyframes.at(id)->SetPose(new_tcw.at(id));
    }

    const auto landmarks = map_->GetAllMapPoints();
    int corrected_landmarks = 0;
    for (const auto& item : landmarks) {
        const auto observations = item.second->GetObs();
        for (const auto& weak_observation : observations) {
            const auto observation = weak_observation.lock();
            if (!observation) continue;
            const auto frame = observation->frame_.lock();
            if (!frame || old_tcw.count(frame->keyframe_id_) == 0) continue;

            const unsigned long anchor_id = frame->keyframe_id_;
            const Vec3 point_in_anchor =
                old_tcw.at(anchor_id) * item.second->Pos();
            const Vec3 corrected_point =
                new_tcw.at(anchor_id).inverse() * point_in_anchor;
            item.second->SetPos(corrected_point);
            ++corrected_landmarks;
            break;
        }
    }

    const size_t loop_count = std::count_if(constraints.begin(), constraints.end(),
        [](const PoseGraphConstraint& c) { return c.is_loop; });
    LOG(INFO) << "Global pose graph optimized " << keyframes.size()
              << " keyframes with " << loop_count
              << " loop constraints; corrected " << corrected_landmarks
              << " landmarks";

    int merged_landmarks = 0;
    std::set<unsigned long> merged_sources;
    {
        std::unique_lock<std::mutex> lock(data_mutex_);
        for (const auto& constraint : loop_constraints_) {
            for (const auto& pair : constraint.fusion_pairs) {
                if (!pair.first || !pair.second) continue;
                MapPoint::Ptr target = pair.first;
                MapPoint::Ptr source = pair.second;
                if (target->ObservedTimes() < source->ObservedTimes()) {
                    std::swap(target, source);
                }
                if (merged_sources.count(source->id_) != 0) continue;
                if ((target->Pos() - source->Pos()).norm() > 0.15) continue;
                if (map_->MergeMapPoints(target, source)) {
                    merged_sources.insert(source->id_);
                    ++merged_landmarks;
                }
            }
        }
    }
    if (merged_landmarks > 0) {
        LOG(INFO) << "Fused " << merged_landmarks
                  << " duplicate map points after loop optimization";
    }

    std::string ba_status = "disabled";
    if (run_global_ba_ &&
        static_cast<int>(keyframes.size()) <= global_ba_max_keyframes_) {
        auto global_landmarks = map_->GetAllMapPoints();
        LOG(INFO) << "Starting global BA with " << keyframes.size()
                  << " keyframes and " << global_landmarks.size()
                  << " landmarks";
        const bool accepted = Optimize(keyframes, global_landmarks, constraints);
        ba_status = accepted ? "ran" : "rejected_loop_regression";
        LOG(INFO) << "Global BA finished: " << ba_status;
    } else {
        ba_status = run_global_ba_ ? "keyframe_limit" : "disabled";
        LOG(INFO) << "Global BA skipped: reason=" << ba_status
                  << " keyframes=" << keyframes.size()
                  << " limit=" << global_ba_max_keyframes_;
    }

    // Report residuals in physical units, separately from weighted graph cost.
    // A small reprojection error or graph cost is not a ground-truth accuracy.
    std::map<unsigned long, SE3> final_tcw;
    double graph_max_t = 0, graph_max_r = 0, final_max_t = 0, final_max_r = 0;
    for (const auto id : ordered_ids) {
        final_tcw[id] = keyframes.at(id)->Pose();
        const SE3 before = old_tcw.at(id).inverse();
        const SE3 graph_delta = before.inverse() * new_tcw.at(id).inverse();
        const SE3 final_delta = before.inverse() * final_tcw.at(id).inverse();
        graph_max_t = std::max(graph_max_t, graph_delta.translation().norm());
        graph_max_r = std::max(graph_max_r, graph_delta.so3().log().norm());
        final_max_t = std::max(final_max_t, final_delta.translation().norm());
        final_max_r = std::max(final_max_r, final_delta.so3().log().norm());
    }
    auto loop_rmse = [&](const std::map<unsigned long, SE3>& poses) {
        double t2 = 0, r2 = 0;
        size_t count = 0;
        for (const auto& c : constraints) {
            if (!c.is_loop || !poses.count(c.from_id) || !poses.count(c.to_id)) continue;
            const SE3 error = c.measurement.inverse() *
                (poses.at(c.from_id) * poses.at(c.to_id).inverse());
            t2 += error.translation().squaredNorm();
            r2 += error.so3().log().squaredNorm();
            ++count;
        }
        return std::make_pair(count ? std::sqrt(t2 / count) : 0.0,
                              count ? std::sqrt(r2 / count) : 0.0);
    };
    const auto residual_before = loop_rmse(old_tcw);
    const auto residual_graph = loop_rmse(new_tcw);
    const auto residual_final = loop_rmse(final_tcw);
    const double elapsed_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - started).count();
    ++optimization_event_;
    LOG(INFO) << "Optimization diagnostics: event=" << optimization_event_
              << " keyframes=" << keyframes.size() << " loops=" << loop_count
              << " cost_before=" << cost_before << " cost_after=" << cost_after
              << " iterations=" << iterations << " ba=" << ba_status
              << " graph_max_translation_m=" << graph_max_t
              << " graph_max_rotation_rad=" << graph_max_r
              << " final_max_translation_m=" << final_max_t
              << " final_max_rotation_rad=" << final_max_r
              << " loop_translation_before_m=" << residual_before.first
              << " loop_translation_graph_m=" << residual_graph.first
              << " loop_translation_final_m=" << residual_final.first
              << " loop_rotation_before_rad=" << residual_before.second
              << " loop_rotation_graph_rad=" << residual_graph.second
              << " loop_rotation_final_rad=" << residual_final.second
              << " elapsed_ms=" << elapsed_ms;
    if (residual_final.first > residual_graph.first + 0.05 ||
        residual_final.second > residual_graph.second + 0.02) {
        LOG(WARNING) << "Loop residual increased after global BA; inspect graph/final diagnostics";
    }
    const std::string output = Config::Get<std::string>("output_dir");
    if (!output.empty()) {
        try {
            cv::utils::fs::createDirectories(output);
            if (!optimization_report_.is_open()) {
                optimization_report_.open(output + "/optimization.csv");
                pose_report_.open(output + "/optimization_poses.csv");
                optimization_report_ << "event,timestamp,keyframes,loops,iterations,cost_before,cost_after,ba,graph_max_translation_m,graph_max_rotation_rad,final_max_translation_m,final_max_rotation_rad,loop_translation_before_m,loop_translation_graph_m,loop_translation_final_m,loop_rotation_before_rad,loop_rotation_graph_rad,loop_rotation_final_rad,elapsed_ms\n";
                pose_report_ << "event,keyframe,timestamp,stage,x,y,z,qx,qy,qz,qw\n";
            }
            if (!optimization_report_ || !pose_report_) {
                LOG(ERROR) << "Cannot write optimization diagnostics to " << output;
            } else {
                optimization_report_ << std::setprecision(12) << optimization_event_ << ','
                    << keyframes.at(ordered_ids.back())->time_stamp_ << ','
                    << keyframes.size() << ',' << loop_count << ',' << iterations << ','
                    << cost_before << ',' << cost_after << ',' << ba_status << ','
                    << graph_max_t << ',' << graph_max_r << ',' << final_max_t << ',' << final_max_r << ','
                    << residual_before.first << ',' << residual_graph.first << ',' << residual_final.first << ','
                    << residual_before.second << ',' << residual_graph.second << ',' << residual_final.second << ','
                    << elapsed_ms << '\n';
                for (const auto id : ordered_ids) {
                    for (const auto& stage : {std::make_pair("before", &old_tcw),
                                              std::make_pair("graph", &new_tcw),
                                              std::make_pair("final", &final_tcw)}) {
                        const SE3 pose = stage.second->at(id).inverse();
                        const auto q = pose.unit_quaternion();
                        const auto t = pose.translation();
                        pose_report_ << std::setprecision(12) << optimization_event_ << ',' << id << ','
                            << keyframes.at(id)->time_stamp_ << ',' << stage.first << ','
                            << t.x() << ',' << t.y() << ',' << t.z() << ','
                            << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w() << '\n';
                    }
                }
                optimization_report_.flush();
                pose_report_.flush();
            }
        } catch (const cv::Exception& error) {
            LOG(ERROR) << "Cannot create diagnostics directory: " << error.what();
        }
    }
}

bool Backend::Optimize(Map::KeyframesType &keyframes,
                       Map::LandmarksType &landmarks,
                       const std::vector<PoseGraphConstraint>& constraints) {
    // Local BA has a six-degree-of-freedom gauge freedom. Fix the oldest
    // keyframe in the active window; an old keyframe outside this window is
    // not connected to the active landmarks and would not constrain BA.
    if (keyframes.empty()) return true;
    auto anchor_iter = std::min_element(
        keyframes.begin(), keyframes.end(),
        [](const auto& lhs, const auto& rhs) { return lhs.first < rhs.first; });

    // setup g2o
    typedef g2o::BlockSolver_6_3 BlockSolverType;
    typedef g2o::LinearSolverCSparse<BlockSolverType::PoseMatrixType>
        LinearSolverType;
    g2o::SparseOptimizer optimizer;
    if (keyframes.size() == 1) {
        // With the only camera fixed there are no free 6D pose blocks.
        // The fixed 6/3 Schur solver asserts on that case. Optimize the 3D
        // landmarks directly with a dynamic block solver instead.
        using LandmarkSolver = g2o::BlockSolverX;
        using LandmarkLinearSolver =
            g2o::LinearSolverCSparse<LandmarkSolver::PoseMatrixType>;
        optimizer.setAlgorithm(new g2o::OptimizationAlgorithmLevenberg(
            g2o::make_unique<LandmarkSolver>(
                g2o::make_unique<LandmarkLinearSolver>())));
    } else {
        optimizer.setAlgorithm(new g2o::OptimizationAlgorithmLevenberg(
            g2o::make_unique<BlockSolverType>(
                g2o::make_unique<LinearSolverType>())));
    }

    // pose 顶点，使用Keyframe id
    std::map<unsigned long, VertexPose *> vertices;
    unsigned long max_kf_id = 0;
    for (auto &keyframe : keyframes) {
        auto kf = keyframe.second;
        VertexPose *vertex_pose = new VertexPose();  // camera vertex_pose
        vertex_pose->setId(kf->keyframe_id_);
        vertex_pose->setEstimate(kf->Pose());
        // A single stereo keyframe still has the same world-frame gauge
        // freedom: stereo fixes scale, not the global pose.
        if (kf->keyframe_id_ == anchor_iter->first) {
            vertex_pose->setFixed(true);
        }
        optimizer.addVertex(vertex_pose);
        if (kf->keyframe_id_ > max_kf_id) {
            max_kf_id = kf->keyframe_id_;
        }

        vertices.insert({kf->keyframe_id_, vertex_pose});
    }

    // 路标顶点，使用路标id索引
    std::map<unsigned long, VertexXYZ *> vertices_landmarks;

    // K 和左右外参
    Mat33 K = cam_left_->K();
    SE3 left_ext = cam_left_->pose();
    SE3 right_ext = cam_right_->pose();

    // edges
    int index = 1;
    const double chi2_th = 5.991;  // 95% quantile for a 2D observation
    std::map<EdgeProjection *, Feature::Ptr> edges_and_features;

    // Wheel constraints participate in local/global BA, not just in published TF.
    // Tie every pose to the oldest keyframe in this optimization window.
    const auto& wheel_anchor = anchor_iter->second;
    if (wheel_options_.enabled && wheel_anchor->has_wheel_odometry_) {
        for (const auto& item : keyframes) {
            if (item.first == anchor_iter->first || !item.second->has_wheel_odometry_) continue;
            auto* edge = new EdgeRelativePose;
            edge->setId(index++);
            edge->setVertex(0, vertices.at(anchor_iter->first));
            edge->setVertex(1, vertices.at(item.first));
            edge->setMeasurement(wheel_anchor->T_odom_camera_.inverse() *
                                 item.second->T_odom_camera_);
            edge->setInformation(wheel_options_.Information(item.second->T_odom_camera_));
            optimizer.addEdge(edge);
        }
    }
    const auto plane_anchor = map_->GetWheelAnchor();
    if (wheel_options_.enabled && wheel_options_.planar && plane_anchor) {
        for (const auto& item : keyframes) {
            if (!item.second->has_wheel_odometry_) continue;
            auto* edge = new EdgePosePrior;
            edge->setId(index++);
            edge->setVertex(0, vertices.at(item.first));
            edge->setMeasurement(item.second->T_odom_camera_.inverse() *
                plane_anchor->T_odom_camera_ * plane_anchor->Pose());
            edge->setInformation(wheel_options_.PlanarInformation(item.second->T_odom_camera_));
            optimizer.addEdge(edge);
        }
    }

    for (const auto& constraint : constraints) {
        if (!constraint.is_loop || !vertices.count(constraint.from_id) ||
            !vertices.count(constraint.to_id)) continue;
        auto* edge = new EdgeRelativePose;
        edge->setId(index++);
        edge->setVertex(0, vertices.at(constraint.from_id));
        edge->setVertex(1, vertices.at(constraint.to_id));
        edge->setMeasurement(constraint.measurement);
        edge->setInformation(constraint.information);
        auto* kernel = new g2o::RobustKernelHuber;
        kernel->setDelta(pose_graph_huber_delta_);
        edge->setRobustKernel(kernel);
        optimizer.addEdge(edge);
    }

    for (auto &landmark : landmarks) {
        if (landmark.second->is_outlier_) continue;
        unsigned long landmark_id = landmark.second->id_;
        auto observations = landmark.second->GetObs();
        for (auto &obs : observations) {
            if (obs.lock() == nullptr) continue;
            auto feat = obs.lock();
            if (feat->is_outlier_ || feat->frame_.lock() == nullptr) continue;

            auto frame = feat->frame_.lock();
            EdgeProjection *edge = nullptr;
            if (feat->is_on_left_image_) {
                edge = new EdgeProjection(K, left_ext);
            } else {
                edge = new EdgeProjection(K, right_ext);
            }

            // 如果landmark还没有被加入优化，则新加一个顶点
            if (vertices_landmarks.find(landmark_id) ==
                vertices_landmarks.end()) {
                VertexXYZ *v = new VertexXYZ;
                v->setEstimate(landmark.second->Pos());
                v->setId(landmark_id + max_kf_id + 1);
                v->setMarginalized(keyframes.size() > 1);
                vertices_landmarks.insert({landmark_id, v});
                optimizer.addVertex(v);
            }


            if (vertices.find(frame->keyframe_id_) !=
                vertices.end() && 
                vertices_landmarks.find(landmark_id) !=
                vertices_landmarks.end()) {
                    edge->setId(index);
                    edge->setVertex(0, vertices.at(frame->keyframe_id_));    // pose
                    edge->setVertex(1, vertices_landmarks.at(landmark_id));  // landmark
                    edge->setMeasurement(toVec2(feat->position_.pt));
                    edge->setInformation(Mat22::Identity());
                    auto rk = new g2o::RobustKernelHuber();
                    rk->setDelta(std::sqrt(chi2_th));
                    edge->setRobustKernel(rk);
                    edges_and_features.insert({edge, feat});
                    optimizer.addEdge(edge);
                    index++;
                }
            else delete edge;
                
        }
    }

    // Alternate optimization and outlier classification. Edges rejected in
    // an early pass no longer pull the camera poses in later passes.
    int cnt_outlier = 0, cnt_inlier = 0;
    for (int iteration = 0; iteration < 4; ++iteration) {
        optimizer.initializeOptimization(0);
        optimizer.optimize(10);
        cnt_outlier = 0;
        cnt_inlier = 0;
        for (auto &ef : edges_and_features) {
            ef.first->computeError();
            if (ef.first->chi2() > chi2_th) {
                ef.first->setLevel(1);
                cnt_outlier++;
            } else {
                ef.first->setLevel(0);
                cnt_inlier++;
            }
        }
        if (iteration == 2) {
            for (auto &ef : edges_and_features) {
                ef.first->setRobustKernel(nullptr);
            }
        }
    }

    // Pixel-only refinement can undo a loop when few landmarks are shared
    // across the revisit. Reject before modifying any pose, point or outlier
    // observation; the already corrected pose-graph state remains intact.
    for (const auto& constraint : constraints) {
        if (!constraint.is_loop || !vertices.count(constraint.from_id) ||
            !vertices.count(constraint.to_id)) continue;
        const SE3 before = constraint.measurement.inverse() *
            keyframes.at(constraint.from_id)->Pose() *
            keyframes.at(constraint.to_id)->Pose().inverse();
        const SE3 after = constraint.measurement.inverse() *
            vertices.at(constraint.from_id)->estimate() *
            vertices.at(constraint.to_id)->estimate().inverse();
        if (!after.matrix().allFinite() ||
            after.translation().norm() > before.translation().norm() + 0.02 ||
            after.so3().log().norm() > before.so3().log().norm() + 0.00872664626) {
            LOG(WARNING) << "Rejected global BA: loop " << constraint.from_id
                         << " -> " << constraint.to_id
                         << " translation " << before.translation().norm()
                         << " -> " << after.translation().norm()
                         << " m, rotation " << before.so3().log().norm()
                         << " -> " << after.so3().log().norm()
                         << " rad; retained pose-graph solution";
            return false;
        }
    }

    for (auto &ef : edges_and_features) {
        if (ef.first->chi2() > chi2_th) {
            ef.second->is_outlier_ = true;
            // remove the observation
            const auto map_point = ef.second->map_point_.lock();
            if (map_point) map_point->RemoveObservation(ef.second);
        } else {
            ef.second->is_outlier_ = false;
        }
    }

    LOG(INFO) << "Outlier/Inlier in optimization: " << cnt_outlier << "/"
              << cnt_inlier;

    // Set pose and lanrmark position
    for (auto &v : vertices) {
        keyframes.at(v.first)->SetPose(v.second->estimate());
    }
    for (auto &v : vertices_landmarks) {
        landmarks.at(v.first)->SetPos(v.second->estimate());
    }
    return true;
}

}  // namespace myslam
