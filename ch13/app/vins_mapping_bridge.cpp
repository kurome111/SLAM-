// ROS 2 integration for the official VINS-Fusion topic contracts.
// Pose adaptation only: no wheel observations are fed into the VINS estimator.
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include "myslam/vins_pose_history.h"

namespace {
using Pose = myslam::VinsPoseHistory::Pose;

bool FromMessage(const geometry_msgs::msg::Pose& message, Pose& pose) {
    const auto& q = message.orientation;
    Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
    const auto& p = message.position;
    if (!rotation.coeffs().allFinite() || rotation.norm() < 1e-9 ||
        !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return false;
    pose = Pose::Identity();
    pose.linear() = rotation.normalized().toRotationMatrix();
    pose.translation() = Eigen::Vector3d(p.x, p.y, p.z);
    return true;
}

Pose FromTransform(const geometry_msgs::msg::Transform& message) {
    geometry_msgs::msg::Pose p;
    p.orientation = message.rotation;
    p.position.x = message.translation.x;
    p.position.y = message.translation.y;
    p.position.z = message.translation.z;
    Pose result;
    if (!FromMessage(p, result)) throw std::runtime_error("Invalid robot transform");
    return result;
}

geometry_msgs::msg::Pose ToMessage(const Pose& pose) {
    geometry_msgs::msg::Pose p;
    p.position.x = pose.translation().x();
    p.position.y = pose.translation().y();
    p.position.z = pose.translation().z();
    const Eigen::Quaterniond q(pose.rotation());
    p.orientation.x = q.x(); p.orientation.y = q.y();
    p.orientation.z = q.z(); p.orientation.w = q.w();
    return p;
}

class VinsMappingBridge : public rclcpp::Node {
 public:
    VinsMappingBridge()
        : Node("vins_mapping_bridge"), buffer_(get_clock()), listener_(buffer_), broadcaster_(*this) {
        initial_yaw_ = declare_parameter<double>("initial_map_yaw", .5);
        if (!std::isfinite(initial_yaw_)) throw std::invalid_argument("Invalid initial_map_yaw");
        map_frame_ = declare_parameter<std::string>("map_frame", "map");
        odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
        body_frame_ = declare_parameter<std::string>("body_frame", "imu_link");
        camera_frame_ = declare_parameter<std::string>("camera_frame", "stereo_left_optical_frame");
        output_dir_ = declare_parameter<std::string>("output_dir", "");
        path_pub_ = create_publisher<nav_msgs::msg::Path>("/visual_slam/path", rclcpp::QoS(1).transient_local());
        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/visual_slam/odometry", 10);
        status_pub_ = create_publisher<std_msgs::msg::UInt8>("/visual_slam/status", rclcpp::QoS(1).transient_local());
        diagnostic_pub_ = create_publisher<std_msgs::msg::String>("/vins/diagnostics", rclcpp::QoS(1).transient_local());
        image_sub_ = create_subscription<sensor_msgs::msg::Image>(
            "/stereo/left/image_rect", rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::Image::ConstSharedPtr image) {
                const auto stamp = rclcpp::Time(image->header.stamp).nanoseconds();
                if (last_image_stamp_ >= 0 && stamp < last_image_stamp_)
                    throw std::runtime_error("Simulation time reset: restart VINS and mapping");
                last_image_stamp_ = stamp;
                image_stamps_.insert(stamp);
            });
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/vins_estimator/odometry", 100,
            [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
                Pose pose;
                if (!FromMessage(message->pose.pose, pose)) return;
                const auto stamp = rclcpp::Time(message->header.stamp).nanoseconds();
                if (have_raw_ && stamp < latest_stamp_)
                    throw std::runtime_error("VINS restarted: restart the mapping session");
                history_.AddRaw(stamp, pose);
                latest_stamp_ = stamp; latest_raw_ = pose; have_raw_ = true;
                PublishLive();
            });
        keyframe_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/vins_estimator/keyframe_pose", 100,
            [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
                Pose pose;
                if (!FromMessage(message->pose.pose, pose)) return;
                const auto stamp = rclcpp::Time(message->header.stamp).nanoseconds();
                history_.AddKeyframe(stamp, pose);
                history_.AddRaw(stamp, pose);
            });
        loop_sub_ = create_subscription<nav_msgs::msg::Path>(
            "/loop_fusion/pose_graph_path", 10,
            [this](nav_msgs::msg::Path::ConstSharedPtr path) {
                myslam::VinsPoseHistory::Poses optimized;
                for (const auto& sample : path->poses) {
                    Pose pose;
                    if (FromMessage(sample.pose, pose))
                        optimized[rclcpp::Time(sample.header.stamp).nanoseconds()] = pose;
                }
                if (!optimized.empty()) history_.SetOptimized(optimized);
            });
        live_timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() { PublishLive(); });
        path_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() { PublishHistory(); });
        PublishStatus(0);
        RCLCPP_INFO(get_logger(), "Waiting for official VINS stereo-IMU initialization; map history uses image-time interpolation (max 0.2 s gap)");
    }

    ~VinsMappingBridge() override {
        if (output_dir_.empty() || path_.poses.empty()) return;
        std::ofstream file(output_dir_ + "/vins_camera_trajectory_map.txt");
        file << std::fixed << std::setprecision(9);
        for (const auto& sample : path_.poses) {
            const auto& p = sample.pose.position; const auto& q = sample.pose.orientation;
            file << rclcpp::Time(sample.header.stamp).seconds() << ' '
                 << p.x << ' ' << p.y << ' ' << p.z << ' '
                 << q.x << ' ' << q.y << ' ' << q.z << ' ' << q.w << '\n';
        }
    }

 private:
    bool Align() {
        if (aligned_) return true;
        if (!have_raw_) return false;
        try {
            const auto stamp = rclcpp::Time(latest_stamp_, RCL_ROS_TIME);
            const auto odom_body = FromTransform(buffer_.lookupTransform(odom_frame_, body_frame_, stamp).transform);
            body_camera_ = FromTransform(buffer_.lookupTransform(body_frame_, camera_frame_, tf2::TimePointZero).transform);
            Pose yaw = Pose::Identity();
            yaw.linear() = Eigen::AngleAxisd(initial_yaw_, Eigen::Vector3d::UnitZ()).toRotationMatrix();
            map_vio_ = yaw * odom_body * latest_raw_.inverse();
            aligned_ = true;
            RCLCPP_INFO(get_logger(), "VINS map aligned at %.6f s with initial yaw %.6f rad", stamp.seconds(), initial_yaw_);
            return true;
        } catch (const tf2::TransformException& error) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for exact-time wheel TF / static IMU extrinsics: %s", error.what());
            return false;
        }
    }

    void PublishStatus(uint8_t value) {
        std_msgs::msg::UInt8 message; message.data = value; status_pub_->publish(message);
    }

    void PublishLive() {
        if (!Align()) return;
        const auto stamp = rclcpp::Time(latest_stamp_, RCL_ROS_TIME);
        const auto age = (now() - stamp).seconds();
        PublishStatus(age > 1.0 ? 3 : 1);
        if (latest_stamp_ <= published_stamp_) return;
        try {
            const auto odom_body = FromTransform(buffer_.lookupTransform(odom_frame_, body_frame_, stamp).transform);
            const Pose map_body = map_vio_ * history_.CorrectionAt(latest_stamp_) * latest_raw_;
            const Pose map_odom = map_body * odom_body.inverse();
            geometry_msgs::msg::TransformStamped tf;
            tf.header.stamp = stamp; tf.header.frame_id = map_frame_; tf.child_frame_id = odom_frame_;
            const auto pose = ToMessage(map_odom);
            tf.transform.translation.x = pose.position.x;
            tf.transform.translation.y = pose.position.y;
            tf.transform.translation.z = pose.position.z;
            tf.transform.rotation = pose.orientation;
            broadcaster_.sendTransform(tf);
            nav_msgs::msg::Odometry odometry;
            odometry.header = tf.header; odometry.child_frame_id = camera_frame_;
            odometry.pose.pose = ToMessage(map_body * body_camera_);
            odom_pub_->publish(odometry);
            published_stamp_ = latest_stamp_;
        } catch (const tf2::TransformException& error) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for image-time wheel TF: %s", error.what());
        }
    }

    void PublishHistory() {
        if (!Align()) return;
        path_.header.frame_id = map_frame_; path_.header.stamp = now(); path_.poses.clear();
        for (int64_t stamp : image_stamps_) {
            Pose pose;
            if (!history_.At(stamp, pose)) continue;
            geometry_msgs::msg::PoseStamped sample;
            sample.header.frame_id = map_frame_;
            sample.header.stamp = rclcpp::Time(stamp, RCL_ROS_TIME);
            sample.pose = ToMessage(map_vio_ * pose * body_camera_);
            path_.poses.push_back(sample);
        }
        if (!path_.poses.empty()) path_pub_->publish(path_);
        std_msgs::msg::String diagnostic;
        diagnostic.data = "raw_poses=" + std::to_string(history_.samples()) +
            " image_poses=" + std::to_string(path_.poses.size()) +
            " optimized_keyframes=" + std::to_string(history_.corrections());
        diagnostic_pub_->publish(diagnostic);
    }

    tf2_ros::Buffer buffer_;
    tf2_ros::TransformListener listener_;
    tf2_ros::TransformBroadcaster broadcaster_;
    myslam::VinsPoseHistory history_;
    Pose latest_raw_ = Pose::Identity(), map_vio_ = Pose::Identity(), body_camera_ = Pose::Identity();
    bool have_raw_ = false, aligned_ = false;
    double initial_yaw_;
    int64_t latest_stamp_ = -1, published_stamp_ = -1, last_image_stamp_ = -1;
    std::string map_frame_, odom_frame_, body_frame_, camera_frame_, output_dir_;
    std::set<int64_t> image_stamps_;
    nav_msgs::msg::Path path_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_, keyframe_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr loop_sub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr status_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diagnostic_pub_;
    rclcpp::TimerBase::SharedPtr live_timer_, path_timer_;
};
}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try { rclcpp::spin(std::make_shared<VinsMappingBridge>()); }
    catch (const std::exception& error) {
        RCLCPP_FATAL(rclcpp::get_logger("vins_mapping_bridge"), "%s", error.what());
        rclcpp::shutdown(); return 1;
    }
    rclcpp::shutdown(); return 0;
}
