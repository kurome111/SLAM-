find_package(Ceres REQUIRED)
find_package(Boost REQUIRED COMPONENTS filesystem program_options system)
find_package(visualization_msgs REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

set(VINS_UPSTREAM "${PROJECT_SOURCE_DIR}/../3rdparty/VINS-Fusion")
if(NOT EXISTS "${VINS_UPSTREAM}/vins_estimator/src/estimator/estimator.cpp")
    message(FATAL_ERROR "Official VINS-Fusion source is missing at ${VINS_UPSTREAM}")
endif()
set(VINS_GENERATED "${CMAKE_CURRENT_BINARY_DIR}/upstream")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/prepare_upstream.py)
execute_process(COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/prepare_upstream.py
                ${VINS_UPSTREAM} ${VINS_GENERATED} COMMAND_ERROR_IS_FATAL ANY)
set(CAMERA_ROOT "${VINS_GENERATED}/camera_models")
file(GLOB CAMERA_SOURCES "${CAMERA_ROOT}/src/camera_models/*.cc" "${CAMERA_ROOT}/src/gpl/*.cc")
add_library(vins_camera_models STATIC ${CAMERA_SOURCES} "${CAMERA_ROOT}/src/sparse_graph/Transform.cc")
target_include_directories(vins_camera_models PUBLIC "${CAMERA_ROOT}/include" ${CERES_INCLUDE_DIRS} ${Boost_INCLUDE_DIRS})
target_link_libraries(vins_camera_models ${OpenCV_LIBS} ${CERES_LIBRARIES} ${Boost_LIBRARIES})

set(VINS_ROOT "${VINS_GENERATED}/vins_estimator/src")
file(GLOB VINS_SOURCES "${VINS_ROOT}/estimator/*.cpp" "${VINS_ROOT}/factor/*.cpp"
     "${VINS_ROOT}/initial/*.cpp" "${VINS_ROOT}/utility/*.cpp" "${VINS_ROOT}/featureTracker/*.cpp")
add_library(vins_official_core STATIC ${VINS_SOURCES})
target_link_libraries(vins_official_core vins_camera_models)
add_executable(vins_fusion_node "${VINS_ROOT}/rosNodeTest.cpp")
target_link_libraries(vins_fusion_node vins_official_core)
add_executable(euroc_vins_replay "${PROJECT_SOURCE_DIR}/tools/euroc/replay_vins_core.cpp")
target_compile_features(euroc_vins_replay PRIVATE cxx_std_17)
target_include_directories(euroc_vins_replay PRIVATE "${VINS_ROOT}")
target_link_libraries(euroc_vins_replay vins_official_core)

set(LOOP_ROOT "${VINS_GENERATED}/loop_fusion/src")
file(GLOB LOOP_SOURCES "${LOOP_ROOT}/ThirdParty/DBoW/*.cpp" "${LOOP_ROOT}/ThirdParty/DUtils/*.cpp"
     "${LOOP_ROOT}/ThirdParty/DVision/*.cpp" "${LOOP_ROOT}/ThirdParty/VocabularyBinary.cpp")
add_executable(vins_loop_fusion_node "${LOOP_ROOT}/pose_graph_node.cpp" "${LOOP_ROOT}/pose_graph.cpp"
    "${LOOP_ROOT}/keyframe.cpp" "${LOOP_ROOT}/utility/CameraPoseVisualization.cpp" ${LOOP_SOURCES})
target_link_libraries(vins_loop_fusion_node vins_camera_models)
foreach(target vins_camera_models vins_official_core vins_fusion_node vins_loop_fusion_node euroc_vins_replay)
    target_include_directories(${target} BEFORE PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/compat ${CMAKE_CURRENT_SOURCE_DIR})
    target_compile_options(${target} PRIVATE "SHELL:-include Eigen/Dense"
                           "SHELL:-include opencv2/imgproc/types_c.h"
                           "SHELL:-include opencv2/imgproc/imgproc_c.h" -Wno-deprecated-declarations)
    ament_target_dependencies(${target} ament_index_cpp cv_bridge geometry_msgs nav_msgs
                              rclcpp sensor_msgs std_msgs visualization_msgs)
endforeach()
install(TARGETS vins_fusion_node vins_loop_fusion_node euroc_vins_replay DESTINATION lib/${PROJECT_NAME})
install(FILES ${VINS_UPSTREAM}/support_files/brief_k10L6.bin ${VINS_UPSTREAM}/support_files/brief_pattern.yml
        DESTINATION share/${PROJECT_NAME}/vins_upstream/support_files)
install(FILES ${VINS_UPSTREAM}/LICENCE ${VINS_UPSTREAM}/UPSTREAM_ARCHIVE.json
        ${VINS_GENERATED}/ros2_compatibility.patch DESTINATION share/${PROJECT_NAME}/vins_upstream)
