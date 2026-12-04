#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <fstream>
#include <functional>
#include <iomanip>
#include <map>
#include <optional>
#include <set>

#include <cv_bridge/cv_bridge.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include "System.h"
#include "Tracking.h"

namespace {
using Pose = Sophus::SE3d;
using Image = sensor_msgs::msg::Image;

Pose ToPose(const geometry_msgs::msg::Transform& msg) {
    return Pose(Eigen::Quaterniond(msg.rotation.w, msg.rotation.x, msg.rotation.y, msg.rotation.z),
                Eigen::Vector3d(msg.translation.x, msg.translation.y, msg.translation.z));
}

geometry_msgs::msg::Pose ToMessage(const Pose& pose) {
    geometry_msgs::msg::Pose msg;
    const auto& t = pose.translation();
    const auto q = pose.unit_quaternion();
    msg.position.x = t.x();
    msg.position.y = t.y();
    msg.position.z = t.z();
    msg.orientation.x = q.x();
    msg.orientation.y = q.y();
    msg.orientation.z = q.z();
    msg.orientation.w = q.w();
    return msg;
}

class OrbStereoImuNode : public rclcpp::Node {
public:
    OrbStereoImuNode()
        : Node("orb_stereo_imu"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_),
          tf_broadcaster_(*this) {
        const auto vocabulary = declare_parameter<std::string>("vocabulary", "");
        const auto config = declare_parameter<std::string>("settings", "");
        const auto directory = declare_parameter<std::string>("output_dir", "");
        initial_yaw_ = declare_parameter<double>("initial_map_yaw", 0.5);
        trajectory_file_ = directory + "/orb_body_trajectory_euroc.txt";
        map_trajectory_file_ = directory + "/orb_camera_trajectory_map.txt";

        cv::setNumThreads(1);
        orb_ = std::make_unique<ORB_SLAM3::System>(vocabulary, config, ORB_SLAM3::System::IMU_STEREO, false);
        const auto durable = rclcpp::QoS(1).transient_local();
        path_pub_ = create_publisher<nav_msgs::msg::Path>("/visual_slam/path", durable);
        status_pub_ = create_publisher<std_msgs::msg::UInt8>("/visual_slam/status", durable);
        inertial_ready_pub_ = create_publisher<std_msgs::msg::Bool>("/orb_slam3/inertial_ready", durable);
        publish_status(0);

        const auto qos = rclcpp::SensorDataQoS().keep_last(256);
        imu_sub_ = create_subscription<sensor_msgs::msg::Imu>("/imu", qos,
            [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) { ReceiveImu(*msg); });
        left_sub_.subscribe(this, "/stereo/left/image_rect", rmw_qos_profile_sensor_data);
        right_sub_.subscribe(this, "/stereo/right/image_rect", rmw_qos_profile_sensor_data);
        stereo_ = std::make_unique<message_filters::TimeSynchronizer<Image, Image>>(left_sub_, right_sub_, 5);
        stereo_->registerCallback(std::bind(&OrbStereoImuNode::ReceiveStereo, this,
                                            std::placeholders::_1, std::placeholders::_2));
        timer_ = create_wall_timer(std::chrono::milliseconds(650), [this] { PublishHistory(); });
        RCLCPP_INFO(get_logger(), "ORB-SLAM3 stereo-IMU ready to receive camera and IMU data");
    }

    ~OrbStereoImuNode() override {
        orb_->Shutdown();
        if (last_path_.poses.empty()) return;
        std::ofstream file(map_trajectory_file_);
        file << std::fixed << std::setprecision(9);
        for (const auto& sample : last_path_.poses) {
            const auto& p = sample.pose.position;
            const auto& q = sample.pose.orientation;
            file << rclcpp::Time(sample.header.stamp).seconds() << ' '
                 << p.x << ' ' << p.y << ' ' << p.z << ' '
                 << q.x << ' ' << q.y << ' ' << q.z << ' ' << q.w << '\n';
        }
    }

private:
    void ReceiveStereo(const Image::ConstSharedPtr& left, const Image::ConstSharedPtr& right) {
        if (frames_.size() == 5) frames_.pop_front();
        frames_.emplace_back(left, right);
        TrackReadyFrames();
    }

    void ReceiveImu(const sensor_msgs::msg::Imu& msg) {
        const auto stamp = rclcpp::Time(msg.header.stamp).nanoseconds();
        if (stamp <= latest_imu_) return;
        latest_imu_ = stamp;
        const auto& a = msg.linear_acceleration;
        const auto& w = msg.angular_velocity;
        imu_.emplace_back(stamp, ORB_SLAM3::IMU::Point(a.x, a.y, a.z, w.x, w.y, w.z, stamp * 1e-9));
        // Bound the pre-image backlog to two seconds at the simulated IMU rate.
        while (imu_.size() > 400) imu_.pop_front();
        TrackReadyFrames();
    }

    void TrackReadyFrames() {
        while (!frames_.empty()) {
            const auto stamp = rclcpp::Time(frames_.front().first->header.stamp).nanoseconds();
            if (latest_imu_ < stamp) return;
            const auto [left, right] = frames_.front();
            frames_.pop_front();
            if (stamp <= last_frame_) continue;
            std::vector<ORB_SLAM3::IMU::Point> samples;
            while (!imu_.empty() && imu_.front().first <= stamp) {
                if (last_frame_ >= 0 && imu_.front().first > last_frame_) {
                    samples.push_back(imu_.front().second);
                }
                imu_.pop_front();
            }
            if (last_frame_ >= 0 && samples.empty()) continue;
            const auto l = cv_bridge::toCvShare(left, "mono8");
            const auto r = cv_bridge::toCvShare(right, "mono8");
            orb_->TrackStereo(l->image, r->image, stamp * 1e-9, samples);
            last_frame_ = stamp;
            const bool tracked = orb_->GetTrackingState() == ORB_SLAM3::Tracking::OK;
            if (tracked) {
                tracked_stamps_.insert(stamp);
                last_tracked_ = stamp;
                if (!inertial_ready_) {
                    for (auto* point : orb_->GetTrackedMapPoints()) {
                        if (!point || point->isBad()) continue;
                        auto* map = point->GetMap();
                        if (map && map->GetIniertialBA2()) {
                            inertial_ready_ = true;
                            std_msgs::msg::Bool ready;
                            ready.data = true;
                            inertial_ready_pub_->publish(ready);
                            RCLCPP_INFO(get_logger(), "ORB-SLAM3 second inertial BA reached");
                        }
                        break;
                    }
                }
            }
        }
    }

    void publish_status(uint8_t status) {
        std_msgs::msg::UInt8 msg;
        msg.data = status;
        status_pub_->publish(msg);
    }

    Pose OdomTo(const std::string& frame, int64_t stamp) {
        return ToPose(tf_buffer_.lookupTransform("odom", frame, rclcpp::Time(stamp, RCL_ROS_TIME)).transform);
    }

    void PublishHistory() {
        if (last_tracked_ < 0) return;
        if (!imu_initialized_ && orb_->GetTimeFromIMUInit() > 0.0) {
            imu_initialized_ = true;
            RCLCPP_INFO(get_logger(), "ORB-SLAM3 inertial initialization completed");
        }
        // The official exporter reconstructs past frames from their optimized
        // reference keyframes, including culled keyframes and loop corrections.
        // Export and TrackStereo are serialized by the ROS executor.
        orb_->SaveTrajectoryEuRoC(trajectory_file_);
        std::ifstream stream(trajectory_file_);
        std::map<int64_t, Pose> poses;
        double stamp, x, y, z, qx, qy, qz, qw;
        while (stream >> stamp >> x >> y >> z >> qx >> qy >> qz >> qw) {
            const auto ns = std::llround(stamp);
            const Eigen::Quaterniond rotation(qw, qx, qy, qz);
            const Eigen::Vector3d position(x, y, z);
            if (tracked_stamps_.count(ns) && position.allFinite() &&
                rotation.coeffs().allFinite() && rotation.norm() > 0.5) {
                poses.insert_or_assign(ns, Pose(rotation.normalized(), position));
            }
        }
        if (poses.empty()) return;
        if (anchor_stamp_ && poses.begin()->first != *anchor_stamp_) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                                  "ORB-SLAM3 export switched maps; restart this mapping run");
            publish_status(3);
            return;
        }

        try {
            if (!map_body_anchor_) {
                const Pose yaw(Eigen::Quaterniond(Eigen::AngleAxisd(initial_yaw_, Eigen::Vector3d::UnitZ())),
                               Eigen::Vector3d::Zero());
                const auto anchor = yaw * OdomTo("imu_link", poses.begin()->first);
                body_camera_ = ToPose(tf_buffer_.lookupTransform(
                    "imu_link", "stereo_left_optical_frame", tf2::TimePointZero).transform);
                map_body_anchor_ = anchor;
                anchor_stamp_ = poses.begin()->first;
                RCLCPP_INFO(get_logger(), "ORB-SLAM3 map aligned at %.3f s", *anchor_stamp_ * 1e-9);
            }
        } catch (const tf2::TransformException&) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "Waiting for the first ORB frame's wheel TF and IMU-to-camera extrinsic");
            return;
        }

        nav_msgs::msg::Path path;
        path.header.frame_id = "map";
        path.header.stamp = now();
        const auto map_orb = *map_body_anchor_ * poses.begin()->second.inverse();
        for (const auto& [ns, body] : poses) {
            geometry_msgs::msg::PoseStamped sample;
            sample.header.frame_id = "map";
            sample.header.stamp = rclcpp::Time(ns, RCL_ROS_TIME);
            sample.pose = ToMessage(map_orb * body * body_camera_);
            path.poses.push_back(sample);
        }
        const auto& [ns, body] = *poses.rbegin();
        try {
            const auto correction = map_orb * body * OdomTo("imu_link", ns).inverse();
            geometry_msgs::msg::TransformStamped tf;
            tf.header = path.poses.back().header;
            tf.child_frame_id = "odom";
            tf.transform.rotation = ToMessage(correction).orientation;
            tf.transform.translation.x = correction.translation().x();
            tf.transform.translation.y = correction.translation().y();
            tf.transform.translation.z = correction.translation().z();
            tf_broadcaster_.sendTransform(tf);
        } catch (const tf2::TransformException&) {
            // The path still has valid camera poses for the occupancy mapper.
        }
        last_path_ = std::move(path);
        path_pub_->publish(last_path_);
        const bool fresh = now().nanoseconds() - ns <= 1500000000;
        publish_status(fresh ? 1 : 3);
    }

    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    tf2_ros::TransformBroadcaster tf_broadcaster_;
    std::unique_ptr<ORB_SLAM3::System> orb_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    message_filters::Subscriber<Image> left_sub_, right_sub_;
    std::unique_ptr<message_filters::TimeSynchronizer<Image, Image>> stereo_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr status_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr inertial_ready_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::deque<std::pair<Image::ConstSharedPtr, Image::ConstSharedPtr>> frames_;
    std::deque<std::pair<int64_t, ORB_SLAM3::IMU::Point>> imu_;
    std::set<int64_t> tracked_stamps_;
    std::optional<int64_t> anchor_stamp_;
    std::optional<Pose> map_body_anchor_;
    Pose body_camera_;
    double initial_yaw_;
    bool imu_initialized_ = false, inertial_ready_ = false;
    int64_t latest_imu_ = -1, last_frame_ = -1, last_tracked_ = -1;
    std::string trajectory_file_, map_trajectory_file_;
    nav_msgs::msg::Path last_path_;
};
}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    {
        const auto node = std::make_shared<OrbStereoImuNode>();
        rclcpp::spin(node);
    }
    if (rclcpp::ok()) rclcpp::shutdown();
}
