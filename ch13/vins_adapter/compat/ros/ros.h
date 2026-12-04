#pragma once
// A deliberately small compile-time ROS 1 API surface backed entirely by
// native ROS 2 messages, publishers and subscriptions. No ROS 1 runtime.
#include <algorithm>
#include <cassert>
#include <cmath>
#include <functional>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include "ros2_messages.h"

namespace ros {
inline rclcpp::Node::SharedPtr& node() { static rclcpp::Node::SharedPtr value; return value; }
inline bool ok() { return rclcpp::ok(); }
inline void shutdown() { rclcpp::shutdown(); }
inline void init(int& argc, char** argv, const std::string& name) {
    rclcpp::init(argc, argv);
    static std::vector<std::string> arguments = rclcpp::remove_ros_arguments(argc, argv);
    argc = static_cast<int>(arguments.size());
    for (int i = 0; i < argc; ++i) argv[i] = &arguments[i][0];
    argv[argc] = nullptr;
    node() = std::make_shared<rclcpp::Node>(name);
}
inline void spin() { rclcpp::spin(node()); }
struct Time {
    explicit Time(double seconds = 0) : value(static_cast<int64_t>(std::llround(seconds * 1e9))) {}
    explicit Time(const builtin_interfaces::msg::Time& stamp) : value(rclcpp::Time(stamp).nanoseconds()) {}
    double toSec() const { return value * 1e-9; }
    operator builtin_interfaces::msg::Time() const { return rclcpp::Time(value, RCL_ROS_TIME); }
    static Time now() { return Time(node()->now().seconds()); }
    int64_t value;
};
inline double seconds(const builtin_interfaces::msg::Time& stamp) { return rclcpp::Time(stamp).seconds(); }
inline double seconds(const Time& stamp) { return stamp.toSec(); }
struct Duration {
    explicit Duration(double value = 0) : value(value) {}
    operator builtin_interfaces::msg::Duration() const { return rclcpp::Duration::from_seconds(value); }
    double value;
};
struct TransportHints { TransportHints& tcpNoDelay() { return *this; } };
struct Subscriber { rclcpp::SubscriptionBase::SharedPtr subscription; };
using SendFunction = std::function<void(const void*)>;
inline std::vector<std::weak_ptr<SendFunction>>& publisher_states() {
    static std::vector<std::weak_ptr<SendFunction>> states;
    return states;
}
inline void cleanup() {
    // Upstream publishers are globals. Release ROS objects while the global
    // rclcpp Context still exists, before static-object destruction begins.
    for (const auto& weak : publisher_states()) if (auto send = weak.lock()) *send = {};
    publisher_states().clear();
    node().reset();
}
class Publisher {
 public:
    std::shared_ptr<SendFunction> send;
    template<class T> void publish(const T& message) const { if (send && *send && ok()) (*send)(&message); }
    template<class T> void publish(const std::shared_ptr<T>& message) const { if (send && *send && ok()) (*send)(message.get()); }
};
class NodeHandle {
 public:
    explicit NodeHandle(const std::string& = "") {}
    std::string resolve(const std::string& topic) const {
        return topic.at(0) == '/' ? topic : std::string("/") + node()->get_name() + "/" + topic;
    }
    template<class T> Publisher advertise(const std::string& topic, int, bool latch = false) {
        auto qos = rclcpp::QoS(10);
        if (latch || topic == "pose_graph_path") qos.keep_last(1).transient_local();
        auto publisher = node()->create_publisher<T>(resolve(topic), qos);
        Publisher wrapper;
        wrapper.send = std::make_shared<SendFunction>([publisher](const void* message) { publisher->publish(*static_cast<const T*>(message)); });
        publisher_states().push_back(wrapper.send);
        return wrapper;
    }
    template<class T> Subscriber subscribe(const std::string& topic, int depth,
        void (*callback)(const std::shared_ptr<const T>&), const TransportHints& = TransportHints()) {
        rclcpp::QoS qos(std::min(depth, 2000));
        if (std::is_same<T, sensor_msgs::msg::Image>::value || std::is_same<T, sensor_msgs::msg::Imu>::value)
            qos.best_effort();
        Subscriber wrapper;
        wrapper.subscription = node()->create_subscription<T>(resolve(topic), qos,
            [callback](std::shared_ptr<const T> message) { callback(message); });
        return wrapper;
    }
    template<class T> bool getParam(const std::string& name, T& value) {
        if (!node()->has_parameter(name)) node()->declare_parameter<T>(name, T());
        return node()->get_parameter(name, value);
    }
    void shutdown() { ros::shutdown(); }
};
namespace package {
inline std::string getPath(const std::string&) {
    return ament_index_cpp::get_package_share_directory("myslam") + "/vins_upstream";
}
}
namespace console {
namespace levels { enum Level { Debug, Info, Warn, Error }; }
inline void set_logger_level(const std::string&, levels::Level) {}
}
}  // namespace ros

#define ROSCONSOLE_DEFAULT_NAME "vins_fusion"
#define ROS_INFO(...) RCLCPP_INFO(rclcpp::get_logger("vins_fusion"), __VA_ARGS__)
#define ROS_WARN(...) RCLCPP_WARN(rclcpp::get_logger("vins_fusion"), __VA_ARGS__)
#define ROS_ERROR(...) RCLCPP_ERROR(rclcpp::get_logger("vins_fusion"), __VA_ARGS__)
#define ROS_DEBUG(...) RCLCPP_DEBUG(rclcpp::get_logger("vins_fusion"), __VA_ARGS__)
#define ROS_INFO_STREAM(msg) RCLCPP_INFO_STREAM(rclcpp::get_logger("vins_fusion"), msg)
#define ROS_WARN_STREAM(msg) RCLCPP_WARN_STREAM(rclcpp::get_logger("vins_fusion"), msg)
#define ROS_ERROR_STREAM(msg) RCLCPP_ERROR_STREAM(rclcpp::get_logger("vins_fusion"), msg)
#define ROS_DEBUG_STREAM(msg) RCLCPP_DEBUG_STREAM(rclcpp::get_logger("vins_fusion"), msg)
#define ROS_ASSERT(condition) do { if (!(condition)) throw std::runtime_error("VINS assertion: " #condition); } while (false)
#define ROS_BREAK() throw std::runtime_error("VINS requested abort")
