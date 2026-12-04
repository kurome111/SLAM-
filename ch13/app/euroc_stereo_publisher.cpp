#include <algorithm>
#include <chrono>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

#include <cv_bridge/cv_bridge.h>
#include <glog/logging.h>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <std_msgs/msg/bool.hpp>

#include "myslam/dataset.h"

namespace myslam_ros2 {

class EurocStereoPublisher : public rclcpp::Node {
   public:
    EurocStereoPublisher() : Node("euroc_stereo_publisher") {
        dataset_dir_ =
            declare_parameter<std::string>("dataset_dir", "V1_01_easy/mav0");
        frame_id_ = declare_parameter<std::string>(
            "camera_frame", "stereo_left_optical_frame");
        const double playback_rate =
            declare_parameter<double>("playback_rate", 1.0);
        const int max_frames = static_cast<int>(
            declare_parameter<std::int64_t>("max_frames", -1));
        const double source_rate =
            declare_parameter<double>("source_rate", 20.0);
        wait_for_slam_ready_ =
            declare_parameter<bool>("wait_for_slam_ready", true);
        if (playback_rate <= 0.0 || source_rate <= 0.0) {
            throw std::invalid_argument(
                "playback_rate and source_rate must be positive");
        }

        dataset_ = std::make_shared<myslam::Dataset>(dataset_dir_, max_frames);
        if (!dataset_->Init()) {
            throw std::runtime_error("Failed to initialize EuRoC dataset: " +
                                     dataset_dir_);
        }
        left_camera_ = dataset_->GetCamera(0);
        right_camera_ = dataset_->GetCamera(1);

        const auto qos = rclcpp::SensorDataQoS();
        left_image_publisher_ = create_publisher<sensor_msgs::msg::Image>(
            "/stereo/left/image_rect", qos);
        right_image_publisher_ = create_publisher<sensor_msgs::msg::Image>(
            "/stereo/right/image_rect", qos);
        left_info_publisher_ = create_publisher<sensor_msgs::msg::CameraInfo>(
            "/stereo/left/camera_info", qos);
        right_info_publisher_ = create_publisher<sensor_msgs::msg::CameraInfo>(
            "/stereo/right/camera_info", qos);
        clock_publisher_ = create_publisher<rosgraph_msgs::msg::Clock>(
            "/clock", rclcpp::QoS(1).best_effort());
        status_subscription_ = create_subscription<std_msgs::msg::UInt8>(
            "/visual_slam/status", rclcpp::QoS(10),
            [this](const std_msgs::msg::UInt8::ConstSharedPtr&) {
                slam_ready_ = true;
            });
        finished_publisher_ = create_publisher<std_msgs::msg::Bool>(
            "/euroc/playback_finished",
            rclcpp::QoS(1).reliable().transient_local());

        const auto period = std::chrono::duration<double>(
            1.0 / (source_rate * playback_rate));
        timer_ = create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(period),
            std::bind(&EurocStereoPublisher::PublishNextFrame, this));
        RCLCPP_INFO(get_logger(),
                    "Publishing rectified EuRoC stereo data from %s at %.2fx",
                    dataset_dir_.c_str(), playback_rate);
    }

   private:
    sensor_msgs::msg::CameraInfo BuildCameraInfo(
        const myslam::Camera::Ptr& camera, const std_msgs::msg::Header& header,
        int width, int height, bool right) const {
        sensor_msgs::msg::CameraInfo info;
        info.header = header;
        info.width = static_cast<std::uint32_t>(width);
        info.height = static_cast<std::uint32_t>(height);
        info.distortion_model = "plumb_bob";
        info.d.assign(5, 0.0);
        info.k = {camera->fx_, 0.0, camera->cx_, 0.0, camera->fy_,
                  camera->cy_, 0.0, 0.0, 1.0};
        info.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
        const double tx = right ? -camera->fx_ * camera->baseline_ : 0.0;
        info.p = {camera->fx_, 0.0, camera->cx_, tx,
                  0.0, camera->fy_, camera->cy_, 0.0,
                  0.0, 0.0, 1.0, 0.0};
        return info;
    }

    void PublishNextFrame() {
        if (sequence_exhausted_) {
            if (++finish_delay_ticks_ < 10) return;
            timer_->cancel();
            std_msgs::msg::Bool finished;
            finished.data = true;
            finished_publisher_->publish(finished);
            RCLCPP_INFO(get_logger(),
                        "EuRoC sequence finished after %zu stereo frames",
                        published_frames_);
            return;
        }
        if (!first_frame_sent_) {
            const bool subscribers_ready =
                left_image_publisher_->get_subscription_count() > 0 &&
                right_image_publisher_->get_subscription_count() > 0 &&
                left_info_publisher_->get_subscription_count() > 0 &&
                right_info_publisher_->get_subscription_count() > 0;
            if (!subscribers_ready) return;
        } else if (wait_for_slam_ready_ && !slam_ready_) {
            return;
        }

        const auto frame = dataset_->NextFrame();
        if (!frame) {
            sequence_exhausted_ = true;
            return;
        }

        const auto stamp = rclcpp::Time(
            static_cast<std::int64_t>(frame->time_stamp_ * 1e9),
            RCL_ROS_TIME);
        std_msgs::msg::Header header;
        header.stamp = stamp;
        header.frame_id = frame_id_;

        rosgraph_msgs::msg::Clock clock;
        clock.clock = stamp;
        clock_publisher_->publish(clock);

        const auto left_info = BuildCameraInfo(
            left_camera_, header, frame->left_img_.cols, frame->left_img_.rows,
            false);
        const auto right_info = BuildCameraInfo(
            right_camera_, header, frame->right_img_.cols,
            frame->right_img_.rows, true);
        left_info_publisher_->publish(left_info);
        right_info_publisher_->publish(right_info);

        auto left = cv_bridge::CvImage(
                        header, sensor_msgs::image_encodings::MONO8,
                        frame->left_img_)
                        .toImageMsg();
        auto right = cv_bridge::CvImage(
                         header, sensor_msgs::image_encodings::MONO8,
                         frame->right_img_)
                         .toImageMsg();
        left_image_publisher_->publish(*left);
        right_image_publisher_->publish(*right);
        ++published_frames_;
        if (!first_frame_sent_) {
            first_frame_sent_ = true;
            RCLCPP_INFO(
                get_logger(),
                "First stereo frame sent; waiting for SLAM initialization");
        }
    }

    std::string dataset_dir_;
    std::string frame_id_;
    myslam::Dataset::Ptr dataset_;
    myslam::Camera::Ptr left_camera_;
    myslam::Camera::Ptr right_camera_;
    std::size_t published_frames_ = 0;
    bool wait_for_slam_ready_ = true;
    bool first_frame_sent_ = false;
    bool slam_ready_ = false;
    bool sequence_exhausted_ = false;
    int finish_delay_ticks_ = 0;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr
        left_image_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr
        right_image_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr
        left_info_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr
        right_info_publisher_;
    rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_publisher_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr finished_publisher_;
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr
        status_subscription_;
};

}  // namespace myslam_ros2

int main(int argc, char** argv) {
    google::InitGoogleLogging(argv[0]);
    FLAGS_logtostderr = true;
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<myslam_ros2::EurocStereoPublisher>());
    } catch (const std::exception& error) {
        RCLCPP_FATAL(rclcpp::get_logger("euroc_stereo_publisher"), "%s",
                     error.what());
        rclcpp::shutdown();
        google::ShutdownGoogleLogging();
        return 1;
    }
    rclcpp::shutdown();
    google::ShutdownGoogleLogging();
    return 0;
}
