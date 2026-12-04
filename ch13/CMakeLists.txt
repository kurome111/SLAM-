cmake_minimum_required(VERSION 3.10)
project(myslam)

set(CMAKE_BUILD_TYPE Release)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_FLAGS "-Wall")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -fopenmp -pthread")

list(APPEND CMAKE_MODULE_PATH ${PROJECT_SOURCE_DIR}/cmake_modules)
list(PREPEND CMAKE_PREFIX_PATH "${PROJECT_SOURCE_DIR}/../3rdparty/Pangolin/install")
list(APPEND CMAKE_PREFIX_PATH "$ENV{HOME}/.local")
if(EXISTS "/opt/ros/humble")
    list(APPEND CMAKE_PREFIX_PATH "/opt/ros/humble")
endif()

# ROS 2 integration is built when ament is available. The non-ROS examples
# continue to work with the same plain CMake build.
find_package(ament_cmake QUIET)
if(ament_cmake_FOUND)
    find_package(ament_index_cpp REQUIRED)
    find_package(cv_bridge REQUIRED)
    find_package(geometry_msgs REQUIRED)
    find_package(message_filters REQUIRED)
    find_package(nav_msgs REQUIRED)
    find_package(rclcpp REQUIRED)
    find_package(rosgraph_msgs REQUIRED)
    find_package(sensor_msgs REQUIRED)
    find_package(std_msgs REQUIRED)
    find_package(tf2 REQUIRED)
    find_package(tf2_ros REQUIRED)
endif()
set(EXECUTABLE_OUTPUT_PATH ${PROJECT_SOURCE_DIR}/bin)
set(LIBRARY_OUTPUT_PATH ${PROJECT_SOURCE_DIR}/lib)

############### dependencies ######################
# Eigen
include_directories("/usr/include/eigen3")

# OpenCV
find_package(OpenCV 4.5.4 REQUIRED)
include_directories(${OpenCV_INCLUDE_DIRS})

# pangolin
find_package(Pangolin REQUIRED)
include_directories(${Pangolin_INCLUDE_DIRS})

# Sophus
find_package(Sophus REQUIRED CONFIG)

# G2O
find_package(g2o REQUIRED CONFIG)

# DBoW3 (built in this repository)
set(DBOW3_ROOT "${PROJECT_SOURCE_DIR}/../3rdparty/DBoW3/install")
find_path(DBOW3_INCLUDE_DIR DBoW3/DBoW3.h
          PATHS "${DBOW3_ROOT}/include" NO_DEFAULT_PATH REQUIRED)
find_library(DBOW3_LIBRARY DBoW3
             PATHS "${DBOW3_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)
include_directories(${DBOW3_INCLUDE_DIR})
list(APPEND CMAKE_BUILD_RPATH "${DBOW3_ROOT}/lib")

# glog
find_package(Glog REQUIRED)
include_directories(${GLOG_INCLUDE_DIRS})

# gtest
find_package(GTest REQUIRED)
include_directories(${GTEST_INCLUDE_DIRS})

# gflags
find_package(GFlags REQUIRED)
include_directories(${GFLAGS_INCLUDE_DIRS})

# csparse
find_package(CSparse REQUIRED)
include_directories(${CSPARSE_INCLUDE_DIR})

set(THIRD_PARTY_LIBS
        ${OpenCV_LIBS}
        Sophus::Sophus
        ${Pangolin_LIBRARIES} GL GLU GLEW glut
        g2o::core g2o::stuff g2o::types_sba g2o::types_slam3d
        g2o::solver_csparse
        g2o::csparse_extension
        ${DBOW3_LIBRARY}
        ${GTEST_BOTH_LIBRARIES}
        ${GLOG_LIBRARIES}
        ${GFLAGS_LIBRARIES}
        pthread
        ${CSPARSE_LIBRARY}
        )

enable_testing()

############### source and test ######################
include_directories(${PROJECT_SOURCE_DIR}/include)
add_subdirectory(src)
add_subdirectory(test)
add_subdirectory(app)
if(ament_cmake_FOUND)
    option(BUILD_VINS_FUSION "Build official VINS-Fusion with native ROS 2 adaptation" ON)
    if(BUILD_VINS_FUSION)
        add_subdirectory(vins_adapter)
    endif()
endif()

if(ament_cmake_FOUND)
    install(TARGETS myslam
            EXPORT myslamTargets
            LIBRARY DESTINATION lib
            ARCHIVE DESTINATION lib
            RUNTIME DESTINATION bin)
    install(DIRECTORY include/ DESTINATION include)
    install(DIRECTORY config launch rviz urdf worlds
            DESTINATION share/${PROJECT_NAME})
    install(FILES
            ${PROJECT_SOURCE_DIR}/../3rdparty/DBoW3/DBow3-master/orbvoc.dbow3
            DESTINATION share/${PROJECT_NAME}/vocabulary)
    install(DIRECTORY ${DBOW3_ROOT}/lib/
            DESTINATION lib
            FILES_MATCHING PATTERN "libDBoW3.so*")
    # Pangolin is installed under ~/.local on this project setup rather than
    # a system linker path. Bundle the resolved shared library so installed
    # ROS 2 executables work after sourcing the package.
    get_target_property(PANGOLIN_LIBRARY_FILE pangolin IMPORTED_LOCATION_RELEASE)
    if(NOT PANGOLIN_LIBRARY_FILE)
        get_target_property(PANGOLIN_LIBRARY_FILE pangolin IMPORTED_LOCATION)
    endif()
    if(PANGOLIN_LIBRARY_FILE)
        install(FILES ${PANGOLIN_LIBRARY_FILE} DESTINATION lib)
    endif()
    ament_export_include_directories(include)
    ament_export_libraries(myslam)
    ament_package()
endif()
