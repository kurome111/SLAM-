add_executable(run_kitti_stereo run_kitti_stereo.cpp)
target_link_libraries(run_kitti_stereo myslam ${THIRD_PARTY_LIBS})

add_executable(run_stereo_slam run_kitti_stereo.cpp)
target_link_libraries(run_stereo_slam myslam ${THIRD_PARTY_LIBS})

if(ament_cmake_FOUND)
    add_executable(vins_mapping_bridge vins_mapping_bridge.cpp)
    ament_target_dependencies(vins_mapping_bridge geometry_msgs nav_msgs rclcpp sensor_msgs std_msgs tf2 tf2_ros)
    install(TARGETS vins_mapping_bridge DESTINATION lib/${PROJECT_NAME})
    add_executable(stereo_slam_node stereo_slam_node.cpp)
    target_link_libraries(stereo_slam_node myslam ${THIRD_PARTY_LIBS})
    ament_target_dependencies(stereo_slam_node
            ament_index_cpp
            cv_bridge
            geometry_msgs
            message_filters
            nav_msgs
            rclcpp
            sensor_msgs
            std_msgs
            tf2
            tf2_ros)
    install(TARGETS stereo_slam_node
            DESTINATION lib/${PROJECT_NAME})

    add_executable(euroc_stereo_publisher euroc_stereo_publisher.cpp)
    target_link_libraries(euroc_stereo_publisher myslam ${THIRD_PARTY_LIBS})
    ament_target_dependencies(euroc_stereo_publisher
            cv_bridge
            rclcpp
            rosgraph_msgs
            sensor_msgs
            std_msgs)
    install(TARGETS euroc_stereo_publisher
            DESTINATION lib/${PROJECT_NAME})

    add_executable(stereo_occupancy_mapper stereo_occupancy_mapper.cpp)
    target_link_libraries(stereo_occupancy_mapper ${OpenCV_LIBS})
    ament_target_dependencies(stereo_occupancy_mapper
            cv_bridge
            geometry_msgs
            message_filters
            nav_msgs
            rclcpp
            sensor_msgs
            std_msgs
            tf2
            tf2_ros)
    install(TARGETS stereo_occupancy_mapper
            DESTINATION lib/${PROJECT_NAME})
endif()
