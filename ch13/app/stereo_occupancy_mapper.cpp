#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <sstream>
#include <vector>

#include <Eigen/Geometry>
#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <opencv2/calib3d.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include "myslam/occupancy_history.h"
#include "myslam/stereo_depth_filter.h"

namespace myslam_ros2 {

using Image = sensor_msgs::msg::Image;
using StereoPolicy =
    message_filters::sync_policies::ApproximateTime<Image, Image>;

class StereoOccupancyMapper : public rclcpp::Node {
   public:
    StereoOccupancyMapper()
        : Node("stereo_occupancy_mapper"),
          tf_buffer_(get_clock()),
          tf_listener_(tf_buffer_) {
        left_topic_ = declare_parameter<std::string>(
            "left_image_topic", "/stereo/left/image_rect");
        right_topic_ = declare_parameter<std::string>(
            "right_image_topic", "/stereo/right/image_rect");
        left_info_topic_ = declare_parameter<std::string>(
            "left_camera_info_topic", "/stereo/left/camera_info");
        right_info_topic_ = declare_parameter<std::string>(
            "right_camera_info_topic", "/stereo/right/camera_info");
        map_frame_ = declare_parameter<std::string>("map_frame", "map");
        camera_frame_ = declare_parameter<std::string>(
            "camera_frame", "stereo_left_optical_frame");
        odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
        resolution_ = declare_parameter<double>("resolution", 0.05);
        width_m_ = declare_parameter<double>("width", 20.0);
        height_m_ = declare_parameter<double>("height", 20.0);
        origin_x_ = declare_parameter<double>("origin_x", -10.0);
        origin_y_ = declare_parameter<double>("origin_y", -10.0);
        baseline_ = declare_parameter<double>("baseline", 0.0);
        min_depth_ = declare_parameter<double>("min_depth", 0.3);
        max_depth_ = declare_parameter<double>("max_depth", 4.0);
        lr_tolerance_ = declare_parameter<double>("lr_tolerance", 1.0);
        max_depth_uncertainty_ = declare_parameter<double>("max_depth_uncertainty", 0.20);
        filter_ground_ = declare_parameter<bool>("filter_ground", true);
        min_obstacle_height_ =
            declare_parameter<double>("min_obstacle_height", 0.08);
        max_obstacle_height_ =
            declare_parameter<double>("max_obstacle_height", 1.5);
        pixel_stride_ = std::max<std::int64_t>(
            1, declare_parameter<std::int64_t>("pixel_stride", 6));
        frame_stride_ = std::max<std::int64_t>(
            1, declare_parameter<std::int64_t>("frame_stride", 3));
        num_disparities_ = std::max<std::int64_t>(
            16, declare_parameter<std::int64_t>("num_disparities", 96));
        num_disparities_ = ((num_disparities_ + 15) / 16) * 16;
        block_size_ = std::max<std::int64_t>(
            3, declare_parameter<std::int64_t>("block_size", 5));
        if (block_size_ % 2 == 0) ++block_size_;

        if (resolution_ <= 0.0 || width_m_ <= 0.0 || height_m_ <= 0.0) {
            throw std::invalid_argument(
                "resolution, width, and height must be positive");
        }
        if (!std::isfinite(min_depth_) || !std::isfinite(max_depth_) ||
            min_depth_ <= 0 || max_depth_ <= min_depth_ ||
            !std::isfinite(lr_tolerance_) || lr_tolerance_ <= 0 ||
            !std::isfinite(max_depth_uncertainty_) || max_depth_uncertainty_ <= 0) {
            throw std::invalid_argument("Invalid stereo depth filter thresholds");
        }
        max_stereo_skew_ = declare_parameter<double>("max_stereo_skew", 0.005);
        depth_diagnostics_ = create_publisher<std_msgs::msg::String>(
            "/stereo/depth/diagnostics", rclcpp::QoS(1).transient_local());
        dense_map_path_ = declare_parameter<std::string>("dense_map_path", "");
        rcl_interfaces::msg::ParameterDescriptor depth_mode_descriptor;
        depth_mode_descriptor.description = "Global map depth policy: legacy or edge_consistency";
        depth_mode_descriptor.read_only = true;
        depth_mode_ = declare_parameter<std::string>("mapping_depth_mode", "legacy", depth_mode_descriptor);
        if (depth_mode_ != "legacy" && depth_mode_ != "edge_consistency") {
            throw std::invalid_argument("mapping_depth_mode must be legacy or edge_consistency");
        }
        if (declare_parameter<bool>("publish_map", true)) {
            InitializeMapping();
        } else {
            if (depth_mode_ != "legacy") {
                throw std::invalid_argument("mapping_depth_mode edge_consistency requires online mapping");
            }
            if (!dense_map_path_.empty()) {
                throw std::invalid_argument("dense_map_path requires online mapping");
            }
            localization_scan_ = create_publisher<sensor_msgs::msg::LaserScan>(
                "/stereo/depth/localization_scan", rclcpp::SensorDataQoS());
            RCLCPP_INFO(get_logger(), "Stereo depth for saved-map localization and avoidance");
        }

        cloud_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
            "/stereo/depth/points", rclcpp::SensorDataQoS());
        raw_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
            "/stereo/depth/raw_points", rclcpp::SensorDataQoS());
        filtered_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
            "/stereo/depth/filtered_points", rclcpp::SensorDataQoS());
        ground_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
            "/stereo/depth/ground_points", rclcpp::SensorDataQoS());

        const auto qos = rclcpp::SensorDataQoS();
        left_info_subscription_ = create_subscription<
            sensor_msgs::msg::CameraInfo>(
            left_info_topic_, qos,
            [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr message) {
                left_info_ = message;
            });
        right_info_subscription_ = create_subscription<
            sensor_msgs::msg::CameraInfo>(
            right_info_topic_, qos,
            [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr message) {
                right_info_ = message;
            });
        left_subscriber_.subscribe(this, left_topic_,
                                   qos.get_rmw_qos_profile());
        right_subscriber_.subscribe(this, right_topic_,
                                    qos.get_rmw_qos_profile());
        synchronizer_ = std::make_shared<
            message_filters::Synchronizer<StereoPolicy>>(
            StereoPolicy(10), left_subscriber_, right_subscriber_);
        synchronizer_->registerCallback(std::bind(
            &StereoOccupancyMapper::StereoCallback, this,
            std::placeholders::_1, std::placeholders::_2));

        stereo_ = cv::StereoSGBM::create(
            0, num_disparities_, block_size_, 8 * block_size_ * block_size_,
            32 * block_size_ * block_size_, 1, 31, 10, 50, 2,
            cv::StereoSGBM::MODE_SGBM_3WAY);
    }

    void SaveDenseMap() {
        if (dense_map_path_.empty()) return;
        // Flush the last path already received, including any pending observations.
        history_->UpdatePoses(poses_);
        constexpr double voxel_size = 0.05;
        constexpr size_t voxel_limit = 1500000;
        struct Voxel {
            Eigen::Vector3d sum = Eigen::Vector3d::Zero();
            size_t count = 0;
        };
        std::map<std::array<int32_t, 3>, Voxel> voxels;
        history_->ForEachObservation([&](const Eigen::Isometry3d& pose,
                                         const myslam::OccupancyHistory::Points& points) {
            for (const auto& point : points) {
                const Eigen::Vector3d world = pose * point.cast<double>();
                const Eigen::Array3d cell = (world.array() / voxel_size).floor();
                if (!cell.isFinite().all() ||
                    (cell.abs() > std::numeric_limits<int32_t>::max()).any()) continue;
                const std::array<int32_t, 3> key{
                    static_cast<int32_t>(cell.x()), static_cast<int32_t>(cell.y()),
                    static_cast<int32_t>(cell.z())};
                auto voxel = voxels.find(key);
                if (voxel == voxels.end()) {
                    if (voxels.size() == voxel_limit) throw std::runtime_error("dense map voxel limit reached");
                    voxel = voxels.emplace(key, Voxel{}).first;
                }
                voxel->second.sum += world;
                ++voxel->second.count;
            }
        });
        if (voxels.empty()) {
            RCLCPP_WARN(get_logger(), "No depth observations with matching SLAM poses; dense map was not exported");
            return;
        }

        const auto temporary = dense_map_path_ + ".tmp";
        std::ofstream stream(temporary);
        stream.imbue(std::locale::classic());
        stream << "ply\nformat ascii 1.0\ncomment frame " << map_frame_
               << "\ncomment voxel_size_m 0.05\nelement vertex " << voxels.size()
               << "\nproperty float x\nproperty float y\nproperty float z\nend_header\n"
               << std::fixed << std::setprecision(5);
        for (const auto& item : voxels) {
            const Eigen::Vector3d point = item.second.sum / item.second.count;
            stream << point.x() << ' ' << point.y() << ' ' << point.z() << '\n';
        }
        stream.close();
        if (!stream || std::rename(temporary.c_str(), dense_map_path_.c_str()) != 0) {
            std::remove(temporary.c_str());
            throw std::runtime_error("cannot save dense map: " + dense_map_path_);
        }
        RCLCPP_INFO(get_logger(), "Saved dense map: %s (%zu points, %zu observations)",
                    dense_map_path_.c_str(), voxels.size(), history_->size());
    }

   private:
    void InitializeMapping() {
        grid_width_ = static_cast<int>(std::ceil(width_m_ / resolution_));
        grid_height_ = static_cast<int>(std::ceil(height_m_ / resolution_));
        const std::size_t cell_count = static_cast<std::size_t>(grid_width_) *
                                       static_cast<std::size_t>(grid_height_);
        grid_data_.assign(cell_count, -1);
        history_.reset(new myslam::OccupancyHistory(
            resolution_, grid_width_, grid_height_, origin_x_, origin_y_,
            min_obstacle_height_, max_obstacle_height_,
            static_cast<size_t>(std::max<int64_t>(1,
                declare_parameter<int64_t>("max_mapping_scans", 2000))), filter_ground_,
            declare_parameter<std::string>("mapping_archive_prefix", "")));
        mapping_diagnostics_ = create_publisher<std_msgs::msg::String>(
            "/mapping/diagnostics", rclcpp::QoS(1).transient_local());
        path_subscription_ = create_subscription<nav_msgs::msg::Path>(
            "/visual_slam/path", rclcpp::QoS(1).reliable().transient_local(),
            [this](nav_msgs::msg::Path::ConstSharedPtr path) {
                if (path->header.frame_id != map_frame_) return;
                last_path_received_ = std::chrono::steady_clock::now();
                has_path_ = true;
                poses_.clear();
                for (const auto& sample : path->poses) {
                    const auto& q = sample.pose.orientation;
                    const auto& p = sample.pose.position;
                    Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
                    if (!rotation.coeffs().allFinite() || rotation.norm() < 1e-9 ||
                        !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
                    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
                    pose.linear() = rotation.normalized().toRotationMatrix();
                    pose.translation() = Eigen::Vector3d(p.x, p.y, p.z);
                    poses_[rclcpp::Time(sample.header.stamp).nanoseconds()] = pose;
                }
            });
        rebuild_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {
            const auto start = std::chrono::steady_clock::now();
            history_->UpdatePoses(poses_);
            const auto updated = std::chrono::steady_clock::now();
            const auto old_grid = grid_data_;
            const bool rebuilt = history_->Rebuild(grid_data_);
            const auto rebuilt_at = std::chrono::steady_clock::now();
            size_t changed = 0, occupied = 0, removed = 0;
            for (size_t i = 0; i < grid_data_.size(); ++i) {
                changed += old_grid[i] != grid_data_[i];
                occupied += grid_data_[i] == 100;
                removed += old_grid[i] == 100 && grid_data_[i] != 100;
            }
            const double elapsed_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - start).count();
            const double update_ms = std::chrono::duration<double, std::milli>(updated - start).count();
            const double rebuild_ms = std::chrono::duration<double, std::milli>(rebuilt_at - updated).count();
            const auto& update = history_->update_stats();
            const auto& work = history_->rebuild_stats();
            const char* reason = update.corrected_scans
                ? (update.new_scans ? "pose_correction+new_scan" : "pose_correction")
                : (update.new_scans ? "new_scan" : "unchanged");
            std::ostringstream report;
            report << "rebuilt=" << rebuilt << " reason=" << reason
                   << " stored=" << history_->size() << " new_scans=" << update.new_scans
                   << " corrected_scans=" << update.corrected_scans
                   << " depth_mode=" << depth_mode_
                   << " confirmed_depth_points=" << update.confirmed_depth_points
                   << " missing_poses=" << update.missing_poses
                   << " waiting_for_pose=" << history_->pending()
                   << " dropped=" << history_->dropped()
                   << " dropped_pending=" << history_->dropped()
                   << " resident_scans=" << history_->resident_scans()
                   << " archived_scans=" << history_->archived_scans()
                   << " archive_bytes=" << history_->archive_bytes()
                   << " cached_votes=" << history_->cached_votes()
                   << " incremental=" << work.incremental
                   << " projected_scans=" << work.projected_scans
                   << " replayed_scans=" << work.replayed_scans
                   << " replayed_votes=" << work.replayed_votes
                   << " applied_votes=" << work.applied_votes
                   << " max_translation_m=" << update.max_translation_m
                   << " max_rotation_rad=" << update.max_rotation_rad
                   << " changed_cells=" << changed << " removed_occupied_cells=" << removed
                   << " occupied_cells=" << occupied << " elapsed_ms=" << elapsed_ms
                   << " update_ms=" << update_ms << " rebuild_ms=" << rebuild_ms
                   << " path_age_wall_s=" << (has_path_ ? std::chrono::duration<double>(
                       start - last_path_received_).count() : -1.0);
            std_msgs::msg::String diagnostic;
            diagnostic.data = report.str();
            mapping_diagnostics_->publish(diagnostic);
            if (rebuilt) {
                PublishMap(now());
                RCLCPP_INFO(get_logger(),
                    "Rebuilt occupancy map from %zu scans using optimized poses (%.1f ms)",
                    history_->size(), elapsed_ms);
                RCLCPP_INFO(get_logger(), "Mapping diagnostics: %s", diagnostic.data.c_str());
            } else {
                RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
                    "Mapping diagnostics: %s", diagnostic.data.c_str());
            }
            if (history_->pending() || history_->dropped()) {
                RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
                    "Mapping scans: stored=%zu waiting_for_pose=%zu dropped_pending=%zu",
                    history_->size(), history_->pending(), history_->dropped());
            }
            if (!archive_path_logged_ && !history_->archive_path().empty()) {
                RCLCPP_INFO(get_logger(), "Historical raw depth scans archived to %s; new scans remain enabled",
                    history_->archive_path().c_str());
                archive_path_logged_ = true;
            }
        });

        map_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
            "/map", rclcpp::QoS(1).reliable().transient_local());
        RCLCPP_INFO(get_logger(),
                    "Stereo occupancy mapper: %dx%d cells at %.3f m, depth mode=%s",
                    grid_width_, grid_height_, resolution_, depth_mode_.c_str());
    }

    void StereoCallback(const Image::ConstSharedPtr& left_message,
                        const Image::ConstSharedPtr& right_message) {
        if (++received_frames_ % frame_stride_ != 0 || !left_info_ ||
            !right_info_) {
            return;
        }
        const double skew = std::abs((rclcpp::Time(left_message->header.stamp) -
            rclcpp::Time(right_message->header.stamp)).seconds());
        if (skew > max_stereo_skew_) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                "Dropping unsynchronized stereo pair: %.6f s", skew);
            return;
        }
        cv::Mat left;
        cv::Mat right;
        try {
            left = cv_bridge::toCvCopy(
                left_message, sensor_msgs::image_encodings::MONO8)->image;
            right = cv_bridge::toCvCopy(
                right_message, sensor_msgs::image_encodings::MONO8)->image;
        } catch (const cv_bridge::Exception& error) {
            RCLCPP_ERROR(get_logger(), "Image conversion failed: %s",
                         error.what());
            return;
        }
        if (left.size() != right.size() || left.cols <= num_disparities_) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "Invalid stereo image dimensions");
            return;
        }

        const bool use_projection = left_info_->p[0] > 0.0;
        const double fx = use_projection ? left_info_->p[0]
                                         : left_info_->k[0];
        const double fy = use_projection ? left_info_->p[5]
                                         : left_info_->k[4];
        const double cx = use_projection ? left_info_->p[2]
                                         : left_info_->k[2];
        const double cy = use_projection ? left_info_->p[6]
                                         : left_info_->k[5];
        double baseline = baseline_;
        if (baseline <= 0.0 && std::abs(right_info_->p[0]) > 1e-9) {
            baseline = std::abs(right_info_->p[3] / right_info_->p[0]);
        }
        if (fx <= 0.0 || fy <= 0.0 || baseline <= 0.0) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "Waiting for valid stereo calibration");
            return;
        }

        const rclcpp::Time stamp(left_message->header.stamp);
        cv::Mat disparity_fixed;
        stereo_->compute(left, right, disparity_fixed);
        cv::Mat flipped_right, flipped_left, reverse_disparity;
        cv::flip(right, flipped_right, 1);
        cv::flip(left, flipped_left, 1);
        stereo_->compute(flipped_right, flipped_left, reverse_disparity);
        myslam::OccupancyHistory::Points points;
        myslam::OccupancyHistory::Points raw_points, mapping_points, candidates;
        const bool confirm_mapping_depth = depth_mode_ == "edge_consistency";
        const double fx_baseline = fx * baseline;
        size_t consistency_rejected = 0, uncertainty_rejected = 0;
        points.reserve(
            static_cast<std::size_t>(left.total()) /
            (pixel_stride_ * pixel_stride_));
        for (int v = pixel_stride_ / 2; v < left.rows; v += pixel_stride_) {
            const auto* disparity_row = disparity_fixed.ptr<std::int16_t>(v);
            for (int u = pixel_stride_ / 2; u < left.cols;
                 u += pixel_stride_) {
                const double disparity = disparity_row[u] / 16.0;
                if (disparity <= 0.5) continue;
                const double depth = fx_baseline / disparity;
                if (!std::isfinite(depth) || depth < min_depth_ ||
                    depth > max_depth_) {
                    continue;
                }
                const Eigen::Vector3d camera_point(
                    (u - cx) * depth / fx, (v - cy) * depth / fy, depth);
                raw_points.push_back(camera_point.cast<float>());
                bool smooth = false;
                auto support = myslam::DisparitySupport::Invalid;
                if (confirm_mapping_depth) {
                    if (myslam::ConsistentStereoMatch(disparity_fixed, reverse_disparity,
                                                      u, v, lr_tolerance_)) {
                        support = myslam::LocalDisparitySupport(disparity_fixed, u, v, lr_tolerance_);
                    }
                    smooth = support == myslam::DisparitySupport::Smooth;
                } else {
                    smooth = myslam::ReliableDisparity(
                        disparity_fixed, reverse_disparity, u, v, lr_tolerance_);
                }
                if (!smooth) ++consistency_rejected;
                if (!smooth && support == myslam::DisparitySupport::Invalid) continue;

                // First-order depth sensitivity assuming 0.5 px disparity error.
                // This is a screening heuristic, not calibrated uncertainty.
                const double sensitivity = 0.5 * depth * depth / fx_baseline;
                if (sensitivity > max_depth_uncertainty_) {
                    if (smooth) ++uncertainty_rejected;
                    continue;
                }
                const auto local_point = camera_point.cast<float>();
                if (smooth) points.push_back(local_point);
                if (confirm_mapping_depth) {
                    if (smooth && sensitivity <= max_depth_uncertainty_ / 2.0)
                        mapping_points.push_back(local_point);
                    else
                        candidates.push_back(local_point);
                }
            }
        }
        PublishPointCloud(stamp, raw_points, raw_publisher_);
        PublishPointCloud(stamp, points, filtered_publisher_);
        size_t ground_count = 0, obstacle_count = 0;
        bool odom_tf = false, plane_fitted = false;
        // Local costmap observations stay in the camera frame. Height filtering
        // uses odom only (continuous), independent of delayed global corrections.
        try {
            const auto tf = tf_buffer_.lookupTransform(odom_frame_, camera_frame_, stamp);
            const auto& q = tf.transform.rotation;
            const auto& t = tf.transform.translation;
            Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
            rotation.normalize();
            std::vector<Eigen::Vector3d> world_points;
            for (const auto& p : points) {
                world_points.push_back(rotation * p.cast<double>() + Eigen::Vector3d(t.x, t.y, t.z));
            }
            const auto plane = filter_ground_ ? myslam::EstimateGround(world_points) : myslam::GroundPlane();
            myslam::OccupancyHistory::Points obstacles, ground;
            for (size_t i = 0; i < points.size(); ++i) {
                const double z = plane.Height(world_points[i]);
                if (z >= min_obstacle_height_ && z <= max_obstacle_height_)
                    obstacles.push_back(points[i]);
                else if (z >= -0.05 && z < min_obstacle_height_)
                    ground.push_back(points[i]);
            }
            // Empty depth is not an observation of free space. Let Nav2's
            // freshness check time out if the camera stops producing depth.
            if (!localization_scan_ || !points.empty()) {
                PublishPointCloud(stamp, obstacles, cloud_publisher_);
            }
            if (localization_scan_) PublishLocalizationScan(stamp, obstacles);
            PublishPointCloud(stamp, ground, ground_publisher_);
            ground_count = ground.size();
            obstacle_count = obstacles.size();
            odom_tf = true;
            plane_fitted = plane.fitted;
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                "Depth filter: raw=%zu accepted=%zu consistency_rejected=%zu uncertainty_rejected=%zu ground=%zu obstacles=%zu plane_fitted=%d",
                raw_points.size(), points.size(), consistency_rejected, uncertainty_rejected,
                ground.size(), obstacles.size(), plane.fitted);
        } catch (const tf2::TransformException&) {
            // Never substitute a different timestamp. Mapping below does not
            // depend on this TF; only this live costmap observation is skipped.
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                "Depth diagnostics: no odom TF at image time; raw/filtered published, ground/obstacles skipped");
        }
        std::ostringstream depth_report;
        depth_report << "stamp_s=" << stamp.seconds()
            << " raw=" << raw_points.size() << " accepted=" << points.size()
            << " consistency_rejected=" << consistency_rejected
            << " uncertainty_rejected=" << uncertainty_rejected
            << " ground=" << ground_count << " obstacles=" << obstacle_count
            << " odom_tf=" << odom_tf << " plane_fitted=" << plane_fitted
            << " max_depth_m=" << max_depth_
            << " sensitivity_limit_m=" << std::sqrt(2 * fx_baseline * max_depth_uncertainty_)
            << " depth_mode=" << depth_mode_
            << " mapping_candidates=" << candidates.size();
        std_msgs::msg::String depth_diagnostic;
        depth_diagnostic.data = depth_report.str();
        depth_diagnostics_->publish(depth_diagnostic);
        if (!history_) return;
        if (confirm_mapping_depth) {
            auto evidence = std::unique_ptr<myslam::StereoDepthEvidence>(
                new myslam::StereoDepthEvidence{
                    std::move(disparity_fixed), std::move(reverse_disparity),
                    fx, fy, cx, cy, fx_baseline,
                    min_depth_, max_depth_, lr_tolerance_, max_depth_uncertainty_});
            history_->Add(stamp.nanoseconds(), std::move(mapping_points),
                          std::move(candidates), std::move(evidence));
        } else {
            history_->Add(stamp.nanoseconds(), std::move(points));
        }
    }

    void PublishLocalizationScan(const rclcpp::Time& stamp,
                                 const myslam::OccupancyHistory::Points& obstacles) {
        // The URDF camera points forward. The optical frame has Z forward
        // and X right. The colocated stereo_left_link has X forward and Y left.
        constexpr float kDegree = 0.017453292519943295f;
        constexpr int kHalfWidth = 30;
        sensor_msgs::msg::LaserScan scan;
        scan.header.stamp = stamp;
        scan.header.frame_id = "stereo_left_link";
        scan.angle_min = -kHalfWidth * kDegree;
        scan.angle_max = kHalfWidth * kDegree;
        scan.angle_increment = kDegree;
        scan.range_min = min_depth_;
        scan.range_max = max_depth_;
        scan.ranges.assign(2 * kHalfWidth + 1, std::numeric_limits<float>::quiet_NaN());

        size_t valid_bins = 0;
        for (const auto& point : obstacles) {
            const float range = std::hypot(point.x(), point.z());
            if (!std::isfinite(range) || range < scan.range_min || range >= scan.range_max)
                continue;
            const float angle = std::atan2(-point.x(), point.z());
            if (angle < scan.angle_min || angle > scan.angle_max) continue;
            const auto bin = std::lround((angle - scan.angle_min) / scan.angle_increment);
            auto& previous = scan.ranges[bin];
            if (std::isnan(previous)) {
                previous = range;
                ++valid_bins;
            } else {
                previous = std::min(previous, range);
            }
        }

        // Unobserved directions stay NaN. The AMCL likelihood field skips them.
        if (valid_bins >= 5) localization_scan_->publish(scan);
    }

    void PublishPointCloud(
        const rclcpp::Time& stamp,
        const std::vector<Eigen::Vector3f>& points,
        const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& publisher) {
        if (publisher->get_subscription_count() == 0) return;
        sensor_msgs::msg::PointCloud2 cloud;
        cloud.header.stamp = stamp;
        cloud.header.frame_id = camera_frame_;
        sensor_msgs::PointCloud2Modifier modifier(cloud);
        modifier.setPointCloud2FieldsByString(1, "xyz");
        modifier.resize(points.size());
        sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
        sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
        sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
        for (const auto& point : points) {
            *x = point.x();
            *y = point.y();
            *z = point.z();
            ++x;
            ++y;
            ++z;
        }
        publisher->publish(cloud);
    }

    void PublishMap(const rclcpp::Time& stamp) {
        nav_msgs::msg::OccupancyGrid map;
        map.header.stamp = stamp;
        map.header.frame_id = map_frame_;
        map.info.map_load_time = stamp;
        map.info.resolution = static_cast<float>(resolution_);
        map.info.width = static_cast<std::uint32_t>(grid_width_);
        map.info.height = static_cast<std::uint32_t>(grid_height_);
        map.info.origin.position.x = origin_x_;
        map.info.origin.position.y = origin_y_;
        map.info.origin.orientation.w = 1.0;
        map.data = grid_data_;
        map_publisher_->publish(map);
    }

    std::string left_topic_;
    std::string right_topic_;
    std::string left_info_topic_;
    std::string right_info_topic_;
    std::string map_frame_;
    std::string camera_frame_;
    std::string odom_frame_;
    double resolution_ = 0.05;
    double width_m_ = 20.0;
    double height_m_ = 20.0;
    double origin_x_ = -10.0;
    double origin_y_ = -10.0;
    double baseline_ = 0.0;
    double min_depth_ = 0.3;
    double max_depth_ = 4.0;
    double lr_tolerance_ = 1.0;
    double max_depth_uncertainty_ = 0.20;
    bool filter_ground_ = true;
    double min_obstacle_height_ = 0.08;
    double max_obstacle_height_ = 1.5;
    int pixel_stride_ = 6;
    int frame_stride_ = 3;
    int num_disparities_ = 96;
    int block_size_ = 5;
    int grid_width_ = 0;
    int grid_height_ = 0;
    std::size_t received_frames_ = 0;
    double max_stereo_skew_ = 0.005;
    std::string dense_map_path_, depth_mode_;
    std::vector<int8_t> grid_data_;
    std::unique_ptr<myslam::OccupancyHistory> history_;
    myslam::OccupancyHistory::Poses poses_;
    bool has_path_ = false;
    std::chrono::steady_clock::time_point last_path_received_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mapping_diagnostics_, depth_diagnostics_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_subscription_;
    rclcpp::TimerBase::SharedPtr rebuild_timer_;
    cv::Ptr<cv::StereoSGBM> stereo_;

    sensor_msgs::msg::CameraInfo::ConstSharedPtr left_info_;
    sensor_msgs::msg::CameraInfo::ConstSharedPtr right_info_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr
        left_info_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr
        right_info_subscription_;
    message_filters::Subscriber<Image> left_subscriber_;
    message_filters::Subscriber<Image> right_subscriber_;
    std::shared_ptr<message_filters::Synchronizer<StereoPolicy>> synchronizer_;
    bool archive_path_logged_ = false;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr localization_scan_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
        cloud_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
        raw_publisher_, filtered_publisher_, ground_publisher_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
};

}  // namespace myslam_ros2

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<myslam_ros2::StereoOccupancyMapper>();
        rclcpp::spin(node);
        node->SaveDenseMap();
    } catch (const std::exception& error) {
        RCLCPP_FATAL(rclcpp::get_logger("stereo_occupancy_mapper"), "%s",
                     error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
