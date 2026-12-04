SET(TEST_SOURCES test_triangulation test_config test_backend_anchor test_keyframe_policy test_occupancy_history test_occupancy_scan_archive test_depth_filter test_online_slam test_projection_jacobian test_wheel_odometry test_vins_pose_history)

FOREACH (test_src ${TEST_SOURCES})
    ADD_EXECUTABLE(${test_src} ${test_src}.cpp)
    TARGET_LINK_LIBRARIES(${test_src} ${THIRD_PARTY_LIBS} myslam)
    ADD_TEST(NAME ${test_src} COMMAND $<TARGET_FILE:${test_src}>)
ENDFOREACH (test_src)
ADD_EXECUTABLE(benchmark_occupancy_history EXCLUDE_FROM_ALL
               ${PROJECT_SOURCE_DIR}/tools/benchmark_occupancy_history.cpp)
TARGET_LINK_LIBRARIES(benchmark_occupancy_history opencv_core)
TARGET_COMPILE_DEFINITIONS(test_online_slam PRIVATE
    MYSLAM_TEST_CONFIG="${PROJECT_SOURCE_DIR}/config/ros2_stereo.yaml")

SET(EUROC_TEST_DATASET "${PROJECT_SOURCE_DIR}/V1_01_easy/mav0")
IF (EXISTS "${EUROC_TEST_DATASET}/cam0/data.csv")
    ADD_EXECUTABLE(test_euroc_dataset test_euroc_dataset.cpp)
    TARGET_LINK_LIBRARIES(test_euroc_dataset ${THIRD_PARTY_LIBS} myslam)
    ADD_TEST(NAME test_euroc_dataset
             COMMAND $<TARGET_FILE:test_euroc_dataset> ${EUROC_TEST_DATASET})
ENDIF ()

FIND_PACKAGE(Python3 COMPONENTS Interpreter)
IF (Python3_Interpreter_FOUND)
    IF (ament_cmake_FOUND)
        ADD_TEST(NAME test_nav2_config
                 COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_nav2_config.py)
    ENDIF ()
    ADD_TEST(NAME test_mapping_diagnostics
             COMMAND ${Python3_EXECUTABLE}
                     ${CMAKE_CURRENT_SOURCE_DIR}/test_mapping_diagnostics.py)
    ADD_TEST(NAME test_sim_assets
             COMMAND ${Python3_EXECUTABLE}
                     ${CMAKE_CURRENT_SOURCE_DIR}/test_sim_assets.py
                     ${PROJECT_SOURCE_DIR}/worlds/stereo_lab.world)
    ADD_TEST(NAME test_evaluate_euroc
             COMMAND ${Python3_EXECUTABLE}
                     ${CMAKE_CURRENT_SOURCE_DIR}/test_evaluate_euroc.py)
    FIND_PROGRAM(XACRO_EXECUTABLE xacro)
    IF (XACRO_EXECUTABLE)
        ADD_TEST(NAME test_vins_calibration
                 COMMAND ${Python3_EXECUTABLE}
                         ${CMAKE_CURRENT_SOURCE_DIR}/test_vins_calibration.py
                         ${XACRO_EXECUTABLE})
        ADD_TEST(NAME test_stereo_robot
                 COMMAND ${Python3_EXECUTABLE}
                         ${CMAKE_CURRENT_SOURCE_DIR}/test_stereo_robot.py
                         ${XACRO_EXECUTABLE}
                         ${PROJECT_SOURCE_DIR}/urdf/stereo_robot.urdf.xacro)
    ENDIF ()
ENDIF ()
