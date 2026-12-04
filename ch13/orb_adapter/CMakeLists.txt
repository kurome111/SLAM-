cmake_minimum_required(VERSION 3.10)
project(ch13_orb_adapter LANGUAGES CXX)
list(PREPEND CMAKE_PREFIX_PATH "${PROJECT_SOURCE_DIR}/../../3rdparty/Pangolin/install")

set(ORB_SLAM3_ROOT "${PROJECT_SOURCE_DIR}/../../3rdparty/ORB_SLAM3" CACHE PATH
    "Path to the built official ORB-SLAM3 checkout")
set(ORB_SLAM3_LIBRARY "${ORB_SLAM3_ROOT}/lib/libORB_SLAM3.so")
if(NOT EXISTS "${ORB_SLAM3_LIBRARY}")
    message(FATAL_ERROR "Build official ORB-SLAM3 first with ./run.sh orb-build")
endif()

find_package(ament_cmake REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(Pangolin REQUIRED)

add_executable(orb_stereo_imu_node orb_stereo_imu_node.cpp)
target_compile_features(orb_stereo_imu_node PRIVATE cxx_std_17)
target_include_directories(orb_stereo_imu_node SYSTEM BEFORE PRIVATE
    "${ORB_SLAM3_ROOT}" "${ORB_SLAM3_ROOT}/include"
    "${ORB_SLAM3_ROOT}/include/CameraModels" "${ORB_SLAM3_ROOT}/Thirdparty/Sophus"
    ${Pangolin_INCLUDE_DIRS})
target_link_libraries(orb_stereo_imu_node "${ORB_SLAM3_LIBRARY}"
    Eigen3::Eigen ${OpenCV_LIBS} ${Pangolin_LIBRARIES})
ament_target_dependencies(orb_stereo_imu_node cv_bridge geometry_msgs message_filters
    nav_msgs rclcpp sensor_msgs std_msgs tf2_ros)
set_target_properties(orb_stereo_imu_node PROPERTIES
    INSTALL_RPATH "${ORB_SLAM3_ROOT}/lib")
install(TARGETS orb_stereo_imu_node DESTINATION lib/myslam)
