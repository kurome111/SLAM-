#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <fstream>
#include <iomanip>
#include <limits.h>
#include <string>
#include <stdexcept>
#include <unistd.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <glog/logging.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <opencv2/core/utils/filesystem.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <std_msgs/msg/bool.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include "myslam/camera.h"
#include "myslam/config.h"
#include "myslam/visual_odometry.h"

namespace myslam_ros2 {

using Image = sensor_msgs::msg::Image;
using StereoPolicy =
    message_filters::sync_policies::ApproximateTime<Image, Image>;
using SE3Type = ::SE3;
using SO3Type = ::SO3;
using Vec3Type = ::Vec3;

SE3Type TransformToSe3(const geometry_msgs::msg::Transform& transform) {
    const auto& q = transform.rotation;
    Eigen::Quaterniond quaternion(q.w, q.x, q.y, q.z);
    quaternion.normalize();
    return SE3Type(
        SO3Type(quaternion.toRotationMatrix()),
        Vec3Type(transform.translation.x, transform.translation.y,
                 transform.translation.z));
}

geometry_msgs::msg::Pose Se3ToPose(const SE3Type& transform) {
    geometry_msgs::msg::Pose pose;
    const Eigen::Quaterniond quaternion(transform.rotationMatrix());
    pose.position.x = transform.translation().x();
    pose.position.y = transform.translation().y();
    pose.position.z = transform.translation().z();
    pose.orientation.x = quaternion.x();
    pose.orientation.y = quaternion.y();
    pose.orientation.z = quaternion.z();
    pose.orientation.w = quaternion.w();
    return pose;
}

geometry_msgs::msg::Transform Se3ToTransform(const SE3Type& transform) {
    geometry_msgs::msg::Transform message;
    const auto pose = Se3ToPose(transform);
    message.translation.x = pose.position.x;
    message.translation.y = pose.position.y;
    message.translation.z = pose.position.z;
    message.rotation = pose.orientation;
    return message;
}

class StereoSlamNode : public rclcpp::Node {
   public:
    StereoSlamNode()
        : Node("stereo_slam_node"),
          tf_buffer_(get_clock()),
          tf_listener_(tf_buffer_),
          tf_broadcaster_(*this) {
        const std::string share =
            ament_index_cpp::get_package_share_directory("myslam");
        config_file_ = declare_parameter<std::string>(
            "config_file", share + "/config/ros2_stereo.yaml");
        vocabulary_path_ = declare_parameter<std::string>(
            "vocabulary_path", share + "/vocabulary/orbvoc.dbow3");
        output_dir_ =
            declare_parameter<std::string>("output_dir", "ros2_output");
        left_topic_ = declare_parameter<std::string>(
            "left_image_topic", "/stereo/left/image_rect");
        right_topic_ = declare_parameter<std::string>(
            "right_image_topic", "/stereo/right/image_rect");
        left_info_topic_ = declare_parameter<std::string>(
            "left_camera_info_topic", "/stereo/left/camera_info");
        right_info_topic_ = declare_parameter<std::string>(
            "right_camera_info_topic", "/stereo/right/camera_info");
        map_frame_ = declare_parameter<std::string>("map_frame", "map");
        odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
        camera_frame_ = declare_parameter<std::string>(
            "camera_frame", "stereo_left_optical_frame");
        image_scale_ = declare_parameter<double>("image_scale", 1.0);
        if (!std::isfinite(image_scale_) || image_scale_ <= 0.0 ||
            image_scale_ > 1.0) {
            throw std::invalid_argument("image_scale must be finite and in (0, 1]");
        }
        fx_ = declare_parameter<double>("fx", 0.0);
        fy_ = declare_parameter<double>("fy", 0.0);
        cx_ = declare_parameter<double>("cx", 0.0);
        cy_ = declare_parameter<double>("cy", 0.0);
        baseline_ = declare_parameter<double>("baseline", 0.0);
        startup_warmup_seconds_ = std::max(
            0.0, declare_parameter<double>("startup_warmup_seconds", 0.0));
        max_stereo_skew_ = declare_parameter<double>("max_stereo_skew", 0.005);
        align_to_odom_ =
            declare_parameter<bool>("align_to_odom", true);
        initial_map_yaw_ = declare_parameter<double>("initial_map_yaw", 0.0);
        if (!std::isfinite(initial_map_yaw_) ||
            (!align_to_odom_ && initial_map_yaw_ != 0.0)) {
            throw std::invalid_argument(
                "initial_map_yaw must be finite; nonzero yaw requires align_to_odom=true");
        }
        T_initial_map_odom_ = SE3Type(
            SO3Type::exp(Vec3Type(0.0, 0.0, initial_map_yaw_)), Vec3Type::Zero());
        use_wheel_odometry_ = declare_parameter<bool>("use_wheel_odometry", false);
        wheel_planar_motion_ = declare_parameter<bool>("wheel_planar_motion", false);
        publish_tf_ = declare_parameter<bool>("publish_tf", true);
        save_on_shutdown_ =
            declare_parameter<bool>("save_on_shutdown", true);
        map_publish_interval_ = static_cast<int>(std::max<std::int64_t>(
            1, declare_parameter<std::int64_t>("map_publish_interval", 10)));
        max_map_points_ = static_cast<int>(std::max<std::int64_t>(
            1, declare_parameter<std::int64_t>("max_map_points", 50000)));
        enable_relocalization_ =
            declare_parameter<bool>("enable_relocalization", true);
        enable_loop_closing_ =
            declare_parameter<bool>("enable_loop_closing", true);

        odometry_publisher_ = create_publisher<nav_msgs::msg::Odometry>(
            "visual_slam/odometry", rclcpp::SensorDataQoS());
        path_publisher_ = create_publisher<nav_msgs::msg::Path>(
            "visual_slam/path", rclcpp::QoS(1).transient_local());
        path_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this]() {
            if (slam_ && alignment_initialized_) PublishPath(now());
        });
        map_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
            "visual_slam/map_points", rclcpp::QoS(1).transient_local());
        status_publisher_ = create_publisher<std_msgs::msg::UInt8>(
            "visual_slam/status", rclcpp::QoS(10));
        playback_finished_subscription_ =
            create_subscription<std_msgs::msg::Bool>(
                "/euroc/playback_finished",
                rclcpp::QoS(1).reliable().transient_local(),
                [this](const std_msgs::msg::Bool::ConstSharedPtr message) {
                    if (!message->data || results_saved_) return;
                    SaveAndStop();
                });

        const auto sensor_qos = rclcpp::SensorDataQoS();
        left_info_subscription_ = create_subscription<
            sensor_msgs::msg::CameraInfo>(
            left_info_topic_, sensor_qos,
            [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr message) {
                left_info_ = message;
            });
        right_info_subscription_ = create_subscription<
            sensor_msgs::msg::CameraInfo>(
            right_info_topic_, sensor_qos,
            [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr message) {
                right_info_ = message;
            });

        left_image_subscriber_.subscribe(
            this, left_topic_, sensor_qos.get_rmw_qos_profile());
        right_image_subscriber_.subscribe(
            this, right_topic_, sensor_qos.get_rmw_qos_profile());
        synchronizer_ = std::make_shared<
            message_filters::Synchronizer<StereoPolicy>>(
            StereoPolicy(10), left_image_subscriber_, right_image_subscriber_);
        synchronizer_->registerCallback(std::bind(
            &StereoSlamNode::StereoCallback, this, std::placeholders::_1,
            std::placeholders::_2));

        RCLCPP_INFO(get_logger(), "Waiting for stereo images on %s and %s",
                    left_topic_.c_str(), right_topic_.c_str());
        RCLCPP_INFO(get_logger(), "Initial map heading relative to odom: %.6f rad",
                    initial_map_yaw_);
    }

    ~StereoSlamNode() override {
        if (slam_ && !results_saved_) slam_->Shutdown(save_on_shutdown_);
    }

   private:
    bool InitializeSlam(const cv::Size& image_size) {
        double fx = fx_, fy = fy_, cx = cx_, cy = cy_, baseline = baseline_;
        if (left_info_) {
            const bool has_projection = left_info_->p[0] > 0.0 &&
                                        left_info_->p[5] > 0.0;
            fx = has_projection ? left_info_->p[0] : left_info_->k[0];
            fy = has_projection ? left_info_->p[5] : left_info_->k[4];
            cx = has_projection ? left_info_->p[2] : left_info_->k[2];
            cy = has_projection ? left_info_->p[6] : left_info_->k[5];
        }
        if (baseline <= 0.0 && right_info_ &&
            std::abs(right_info_->p[0]) > 1e-9) {
            baseline = std::abs(right_info_->p[3] / right_info_->p[0]);
        }
        if (fx <= 0.0 || fy <= 0.0 || baseline <= 0.0) {
            RCLCPP_ERROR_THROTTLE(
                get_logger(), *get_clock(), 5000,
                "No valid rectified stereo calibration. Publish CameraInfo "
                "or set fx/fy/cx/cy/baseline parameters.");
            return false;
        }
        if (image_scale_ <= 0.0 || image_scale_ > 1.0) {
            RCLCPP_ERROR(get_logger(), "image_scale must be in (0, 1]");
            return false;
        }
        fx *= image_scale_;
        fy *= image_scale_;
        cx *= image_scale_;
        cy *= image_scale_;

        myslam::Config::ClearOverrides();
        myslam::Config::SetOverride("enable_viewer", "0");
        myslam::Config::SetOverride("enable_dense_mapping", "0");
        myslam::Config::SetOverride("odometry.enabled", use_wheel_odometry_ ? "1" : "0");
        myslam::Config::SetOverride("odometry.planar", wheel_planar_motion_ ? "1" : "0");
        myslam::Config::SetOverride(
            "enable_relocalization", enable_relocalization_ ? "1" : "0");
        myslam::Config::SetOverride(
            "enable_loop_closing", enable_loop_closing_ ? "1" : "0");
        myslam::Config::SetOverride("loop.vocabulary_path", vocabulary_path_);
        output_dir_ = AbsolutePath(output_dir_);
        myslam::Config::SetOverride("output_dir", output_dir_);
        myslam::Config::SetOverride(
            "dense.output_path", output_dir_ + "/dense_mesh.ply");

        auto left_camera = std::make_shared<myslam::Camera>(
            fx, fy, cx, cy, baseline, SE3Type());
        auto right_camera = std::make_shared<myslam::Camera>(
            fx, fy, cx, cy, baseline,
            SE3Type(SO3Type(), Vec3Type(-baseline, 0.0, 0.0)));
        slam_ = std::make_shared<myslam::VisualOdometry>(config_file_);
        if (!slam_->InitOnline(left_camera, right_camera)) {
            RCLCPP_ERROR(get_logger(), "Failed to initialize stereo SLAM");
            slam_.reset();
            return false;
        }
        RCLCPP_INFO(
            get_logger(),
            "Stereo SLAM initialized: image=%dx%d fx=%.3f fy=%.3f "
            "cx=%.3f cy=%.3f baseline=%.4f m",
            image_size.width, image_size.height, fx, fy, cx, cy, baseline);
        RCLCPP_INFO(get_logger(), "Results will be saved to %s",
                    output_dir_.c_str());
        RCLCPP_INFO(get_logger(), "Wheel odometry fusion: enabled=%d planar=%d (exact image-time TF required)",
                    use_wheel_odometry_, wheel_planar_motion_);
        if (use_wheel_odometry_) {
            try {
                cv::utils::fs::createDirectories(output_dir_);
                wheel_diagnostics_.open(output_dir_ + "/wheel_consistency.csv");
                if (wheel_diagnostics_) {
                    wheel_diagnostics_ << "timestamp,visual_x,visual_y,visual_z,wheel_x,wheel_y,wheel_z,height_error_m,tilt_error_rad,status\n";
                } else {
                    RCLCPP_WARN(get_logger(), "Cannot open wheel_consistency.csv");
                }
            } catch (const cv::Exception& error) {
                RCLCPP_WARN(get_logger(), "Cannot create wheel diagnostics: %s", error.what());
            }
        }
        return true;
    }

    static std::string AbsolutePath(const std::string& path) {
        if (path.empty() || path.front() == '/') return path;
        char cwd[PATH_MAX];
        if (!getcwd(cwd, sizeof(cwd))) return path;
        return std::string(cwd) + "/" + path;
    }

    void SaveAndStop() {
        if (!slam_) {
            RCLCPP_WARN(get_logger(),
                        "Playback finished before SLAM was initialized");
            return;
        }
        RCLCPP_INFO(get_logger(), "Playback finished; saving SLAM results");
        slam_->Shutdown(true);
        results_saved_ = true;
        RCLCPP_INFO(get_logger(), "SLAM results saved to %s",
                    output_dir_.c_str());
    }

    void StereoCallback(const Image::ConstSharedPtr& left_message,
                        const Image::ConstSharedPtr& right_message) {
        if (results_saved_) return;
        const rclcpp::Time stamp(left_message->header.stamp);
        const double stereo_skew = std::abs(
            (stamp - rclcpp::Time(right_message->header.stamp)).seconds());
        if (stereo_skew > max_stereo_skew_) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                "Dropping unsynchronized stereo pair: %.6f s", stereo_skew);
            return;
        }
        cv::Mat left, right;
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
        if (left.size() != right.size()) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                                  "Left/right image sizes do not match");
            return;
        }
        if (image_scale_ != 1.0) {
            const cv::Size scaled_size(cvRound(left.cols * image_scale_),
                                       cvRound(left.rows * image_scale_));
            if (scaled_size.width < 1 || scaled_size.height < 1) {
                RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                    "image_scale produces an empty image");
                return;
            }
            cv::resize(left, left, scaled_size, 0, 0,
                       cv::INTER_AREA);
            cv::resize(right, right, scaled_size, 0, 0,
                       cv::INTER_AREA);
        }
        if (!slam_) {
            if (!InitializeSlam(left.size())) return;
            // Vocabulary loading can take many seconds. This triggering pair
            // may be from robot spawn time and must not seed the initial map.
            PublishStatus();
            RCLCPP_INFO(get_logger(),
                "SLAM components ready; discarding the pair used to load the "
                "vocabulary and waiting for subsequent stereo images");
            return;
        }
        if (startup_ready_stamp_ < 0.0) {
            startup_ready_stamp_ = stamp.seconds() + startup_warmup_seconds_;
        }
        if (stamp.seconds() < startup_ready_stamp_) {
            PublishStatus();
            return;
        }
        if (last_processed_stamp_ >= 0.0) {
            const double gap = stamp.seconds() - last_processed_stamp_;
            if (gap <= 0.0) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                    "Dropping non-increasing image timestamp; restart SLAM "
                    "after resetting simulation time");
                return;
            }
            if (gap > 1.0) {
                RCLCPP_WARN(get_logger(),
                    "Stereo frame gap %.3f s; LK tracking may fail across "
                    "large motion", gap);
            }
        }
        SE3Type T_odom_camera;
        const bool has_odom_transform = LookupOdomCamera(stamp, T_odom_camera);
        if (use_wheel_odometry_ && !has_odom_transform) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                "Wheel fusion waiting for exact image-time odometry; pair not processed");
            return;
        }
        last_processed_stamp_ = stamp.seconds();

        slam_->AddStereoFrame(stamp.seconds(), left, right,
                              use_wheel_odometry_ ? &T_odom_camera : nullptr);
        PublishStatus();
        const auto status = slam_->GetFrontendStatus();
        if (status != myslam::FrontendStatus::TRACKING_GOOD &&
            status != myslam::FrontendStatus::TRACKING_BAD) {
            return;
        }
        const auto frame = slam_->GetCurrentFrame();
        if (!frame) return;
        const SE3Type T_slam_camera = frame->Pose().inverse();

        if (!alignment_initialized_) {
            if (align_to_odom_) {
                if (!has_odom_transform) return;
                // Odom starts at zero heading even if Gazebo spawns the robot
                // rotated in world. Apply the known initial heading to every
                // map output through this single alignment, leaving odom local.
                T_map_slam_ = T_initial_map_odom_ * T_odom_camera *
                              T_slam_camera.inverse();
            }
            alignment_initialized_ = true;
        }

        const SE3Type T_map_camera = T_map_slam_ * T_slam_camera;
        if (use_wheel_odometry_ && wheel_diagnostics_) {
            const SE3Type T_map_wheel = T_initial_map_odom_ * T_odom_camera;
            const Vec3Type up_visual = T_map_camera.rotationMatrix().transpose() * Vec3Type::UnitZ();
            const Vec3Type up_wheel = T_map_wheel.rotationMatrix().transpose() * Vec3Type::UnitZ();
            const double tilt = std::acos(std::max(-1., std::min(1., up_visual.dot(up_wheel))));
            const auto& visual = T_map_camera.translation();
            const auto& wheel = T_map_wheel.translation();
            wheel_diagnostics_ << std::setprecision(12) << stamp.seconds() << ','
                << visual.x() << ',' << visual.y() << ',' << visual.z() << ','
                << wheel.x() << ',' << wheel.y() << ',' << wheel.z() << ','
                << visual.z() - wheel.z() << ',' << tilt << ',' << static_cast<int>(status) << '\n';
            if (++wheel_log_frames_ % 20 == 0) wheel_diagnostics_.flush();
        }
        PublishOdometry(stamp, T_map_camera);
        if (publish_tf_) {
            if (has_odom_transform) {
                PublishMapToOdom(
                    stamp, T_map_camera * T_odom_camera.inverse());
            } else if (!align_to_odom_) {
                PublishMapToCamera(stamp, T_map_camera);
            }
        }
        if (++processed_frames_ % map_publish_interval_ == 0) {
            PublishMap(stamp);
        }
    }

    bool LookupOdomCamera(const rclcpp::Time& stamp,
                          SE3Type& T_odom_camera) {
        if (!align_to_odom_ && !use_wheel_odometry_) return false;
        try {
            const auto transform = tf_buffer_.lookupTransform(
                odom_frame_, camera_frame_, stamp,
                std::chrono::milliseconds(30));
            T_odom_camera = TransformToSe3(transform.transform);
            return true;
        } catch (const tf2::TransformException& exact_error) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                "Skipping map->odom update: no odometry at image time: %s",
                exact_error.what());
            return false;
        }
    }

    void PublishStatus() {
        std_msgs::msg::UInt8 message;
        message.data = static_cast<std::uint8_t>(slam_->GetFrontendStatus());
        status_publisher_->publish(message);
        if (last_reported_status_ != message.data) {
            const auto frame = slam_->GetCurrentFrame();
            RCLCPP_INFO(get_logger(),
                "Frontend status %d -> %u (0=INIT, 1=GOOD, 2=WEAK, 3=LOST), "
                "timestamp=%.3f, features=%zu. See LK and Outlier/Inlier logs "
                "for tracking failures; TF availability does not set this status.",
                last_reported_status_, static_cast<unsigned>(message.data),
                frame ? frame->time_stamp_ : 0.0,
                frame ? frame->features_left_.size() : std::size_t(0));
            last_reported_status_ = message.data;
        }
    }

    void PublishOdometry(const rclcpp::Time& stamp,
                         const SE3Type& T_map_camera) {
        nav_msgs::msg::Odometry message;
        message.header.stamp = stamp;
        message.header.frame_id = map_frame_;
        message.child_frame_id = camera_frame_;
        message.pose.pose = Se3ToPose(T_map_camera);
        const double variance =
            slam_->GetFrontendStatus() == myslam::FrontendStatus::TRACKING_GOOD
                ? 0.01
                : 0.10;
        message.pose.covariance[0] = variance;
        message.pose.covariance[7] = variance;
        message.pose.covariance[14] = variance;
        message.pose.covariance[21] = variance;
        message.pose.covariance[28] = variance;
        message.pose.covariance[35] = variance;
        odometry_publisher_->publish(message);
    }

    void PublishPath(const rclcpp::Time& stamp) {
        nav_msgs::msg::Path path;
        path.header.stamp = stamp;
        path.header.frame_id = map_frame_;
        for (const auto& sample : slam_->GetTrajectory()) {
            geometry_msgs::msg::PoseStamped pose;
            pose.header.frame_id = map_frame_;
            pose.header.stamp = rclcpp::Time(
                static_cast<std::int64_t>(sample.timestamp * 1e9));
            pose.pose = Se3ToPose(T_map_slam_ * sample.T_w_c);
            path.poses.push_back(std::move(pose));
        }
        path_publisher_->publish(path);
    }

    void PublishMap(const rclcpp::Time& stamp) {
        // Copy one coherent snapshot while the optimizer is excluded.
        std::unique_lock<std::mutex> map_lock(slam_->GetMap()->UpdateMutex());
        const auto landmarks = slam_->GetMap()->GetAllMapPoints();
        const std::size_t stride = std::max<std::size_t>(
            1, (landmarks.size() + max_map_points_ - 1) / max_map_points_);
        std::vector<Vec3Type> points;
        points.reserve(std::min<std::size_t>(landmarks.size(), max_map_points_));
        std::size_t index = 0;
        for (const auto& item : landmarks) {
            if (index++ % stride != 0 || !item.second ||
                item.second->is_outlier_) {
                continue;
            }
            const Vec3Type point = T_map_slam_ * item.second->Pos();
            if (point.allFinite()) points.push_back(point);
        }
        map_lock.unlock();

        sensor_msgs::msg::PointCloud2 cloud;
        cloud.header.stamp = stamp;
        cloud.header.frame_id = map_frame_;
        sensor_msgs::PointCloud2Modifier modifier(cloud);
        modifier.setPointCloud2FieldsByString(1, "xyz");
        modifier.resize(points.size());
        sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
        sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
        sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
        for (const auto& point : points) {
            *x = static_cast<float>(point.x());
            *y = static_cast<float>(point.y());
            *z = static_cast<float>(point.z());
            ++x;
            ++y;
            ++z;
        }
        map_publisher_->publish(cloud);
    }

    void PublishMapToOdom(const rclcpp::Time& stamp,
                          const SE3Type& T_map_odom) {
        geometry_msgs::msg::TransformStamped message;
        message.header.stamp = stamp;
        message.header.frame_id = map_frame_;
        message.child_frame_id = odom_frame_;
        message.transform = Se3ToTransform(T_map_odom);
        tf_broadcaster_.sendTransform(message);
    }

    void PublishMapToCamera(const rclcpp::Time& stamp,
                            const SE3Type& T_map_camera) {
        geometry_msgs::msg::TransformStamped message;
        message.header.stamp = stamp;
        message.header.frame_id = map_frame_;
        message.child_frame_id = camera_frame_;
        message.transform = Se3ToTransform(T_map_camera);
        tf_broadcaster_.sendTransform(message);
    }

    std::string config_file_;
    std::string vocabulary_path_;
    std::string output_dir_;
    std::string left_topic_;
    std::string right_topic_;
    std::string left_info_topic_;
    std::string right_info_topic_;
    std::string map_frame_;
    std::string odom_frame_;
    std::string camera_frame_;
    double image_scale_ = 1.0;
    double fx_ = 0.0;
    double fy_ = 0.0;
    double cx_ = 0.0;
    double cy_ = 0.0;
    double baseline_ = 0.0;
    double startup_warmup_seconds_ = 0.0;
    double max_stereo_skew_ = 0.005;
    double initial_map_yaw_ = 0.0;
    double startup_ready_stamp_ = -1.0;
    double last_processed_stamp_ = -1.0;
    int last_reported_status_ = -1;
    bool align_to_odom_ = true;
    bool use_wheel_odometry_ = false;
    bool wheel_planar_motion_ = false;
    std::ofstream wheel_diagnostics_;
    size_t wheel_log_frames_ = 0;
    bool publish_tf_ = true;
    bool save_on_shutdown_ = true;
    bool enable_relocalization_ = true;
    bool enable_loop_closing_ = true;
    int map_publish_interval_ = 10;
    int max_map_points_ = 50000;
    std::size_t processed_frames_ = 0;
    bool alignment_initialized_ = false;
    bool results_saved_ = false;
    SE3Type T_map_slam_;
    SE3Type T_initial_map_odom_;

    std::shared_ptr<myslam::VisualOdometry> slam_;
    sensor_msgs::msg::CameraInfo::ConstSharedPtr left_info_;
    sensor_msgs::msg::CameraInfo::ConstSharedPtr right_info_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr
        left_info_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr
        right_info_subscription_;
    message_filters::Subscriber<Image> left_image_subscriber_;
    message_filters::Subscriber<Image> right_image_subscriber_;
    std::shared_ptr<message_filters::Synchronizer<StereoPolicy>> synchronizer_;

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_publisher_;
    rclcpp::TimerBase::SharedPtr path_timer_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_publisher_;
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr status_publisher_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr
        playback_finished_subscription_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    tf2_ros::TransformBroadcaster tf_broadcaster_;
};

}  // namespace myslam_ros2

int main(int argc, char** argv) {
    google::InitGoogleLogging(argv[0]);
    FLAGS_logtostderr = true;
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<myslam_ros2::StereoSlamNode>());
    } catch (const std::exception& error) {
        RCLCPP_FATAL(rclcpp::get_logger("stereo_slam_node"), "%s", error.what());
        rclcpp::shutdown();
        google::ShutdownGoogleLogging();
        return 1;
    }
    rclcpp::shutdown();
    google::ShutdownGoogleLogging();
    return 0;
}
