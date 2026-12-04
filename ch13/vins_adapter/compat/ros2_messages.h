#pragma once
#include <geometry_msgs/msg/point32.hpp>
#include <sensor_msgs/msg/channel_float32.hpp>
namespace geometry_msgs { using Point32 = msg::Point32; }
namespace sensor_msgs { using ChannelFloat32 = msg::ChannelFloat32; }
#include <std_msgs/msg/header.hpp>
namespace std_msgs { using Header = msg::Header;
using HeaderPtr = msg::Header::SharedPtr;
using HeaderConstPtr = msg::Header::ConstSharedPtr; }
#include <std_msgs/msg/float32.hpp>
namespace std_msgs { using Float32 = msg::Float32;
using Float32Ptr = msg::Float32::SharedPtr;
using Float32ConstPtr = msg::Float32::ConstSharedPtr; }
#include <std_msgs/msg/bool.hpp>
namespace std_msgs { using Bool = msg::Bool;
using BoolPtr = msg::Bool::SharedPtr;
using BoolConstPtr = msg::Bool::ConstSharedPtr; }
#include <std_msgs/msg/color_rgba.hpp>
namespace std_msgs { using ColorRGBA = msg::ColorRGBA;
using ColorRGBAPtr = msg::ColorRGBA::SharedPtr;
using ColorRGBAConstPtr = msg::ColorRGBA::ConstSharedPtr; }
#include <sensor_msgs/msg/imu.hpp>
namespace sensor_msgs { using Imu = msg::Imu;
using ImuPtr = msg::Imu::SharedPtr;
using ImuConstPtr = msg::Imu::ConstSharedPtr; }
#include <sensor_msgs/msg/point_cloud.hpp>
namespace sensor_msgs { using PointCloud = msg::PointCloud;
using PointCloudPtr = msg::PointCloud::SharedPtr;
using PointCloudConstPtr = msg::PointCloud::ConstSharedPtr; }
#include <sensor_msgs/msg/image.hpp>
namespace sensor_msgs { using Image = msg::Image;
using ImagePtr = msg::Image::SharedPtr;
using ImageConstPtr = msg::Image::ConstSharedPtr; }
#include <sensor_msgs/msg/nav_sat_fix.hpp>
namespace sensor_msgs { using NavSatFix = msg::NavSatFix;
using NavSatFixPtr = msg::NavSatFix::SharedPtr;
using NavSatFixConstPtr = msg::NavSatFix::ConstSharedPtr; }
#include <nav_msgs/msg/path.hpp>
namespace nav_msgs { using Path = msg::Path;
using PathPtr = msg::Path::SharedPtr;
using PathConstPtr = msg::Path::ConstSharedPtr; }
#include <nav_msgs/msg/odometry.hpp>
namespace nav_msgs { using Odometry = msg::Odometry;
using OdometryPtr = msg::Odometry::SharedPtr;
using OdometryConstPtr = msg::Odometry::ConstSharedPtr; }
#include <geometry_msgs/msg/point_stamped.hpp>
namespace geometry_msgs { using PointStamped = msg::PointStamped;
using PointStampedPtr = msg::PointStamped::SharedPtr;
using PointStampedConstPtr = msg::PointStamped::ConstSharedPtr; }
namespace geometry_msgs { using Point = msg::Point; }
#include <geometry_msgs/msg/pose_stamped.hpp>
namespace geometry_msgs { using PoseStamped = msg::PoseStamped;
using PoseStampedPtr = msg::PoseStamped::SharedPtr;
using PoseStampedConstPtr = msg::PoseStamped::ConstSharedPtr; }
#include <visualization_msgs/msg/marker.hpp>
namespace visualization_msgs { using Marker = msg::Marker;
using MarkerPtr = msg::Marker::SharedPtr;
using MarkerConstPtr = msg::Marker::ConstSharedPtr; }
#include <visualization_msgs/msg/marker_array.hpp>
namespace visualization_msgs { using MarkerArray = msg::MarkerArray;
using MarkerArrayPtr = msg::MarkerArray::SharedPtr;
using MarkerArrayConstPtr = msg::MarkerArray::ConstSharedPtr; }
