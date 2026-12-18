# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.16)
project(online_camera_calibration LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(apriltag REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rpp_camera_msgs REQUIRED)
find_package(rpp_camera_shm REQUIRED)
find_package(image_transport REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

set(warning_options -Wall -Wextra -Wpedantic)

# Core library: detection, configuration, fusion, calibration state and storage.
# It does not depend on ROS and is exported for other packages.
add_library(${PROJECT_NAME}_core SHARED
  src/apriltag_detector.cpp
  src/apriltag_families.cpp
  src/calibration_state.cpp
  src/calibration_store.cpp
  src/configuration.cpp
  src/configuration_validation.cpp
  src/input_contract.cpp
  src/pose_fusion.cpp
  src/transform_math.cpp)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME}_core
  PUBLIC Eigen3::Eigen opencv_core
  PRIVATE apriltag::apriltag opencv_imgproc opencv_calib3d yaml-cpp::yaml-cpp)
target_compile_options(${PROJECT_NAME}_core PRIVATE ${warning_options})

add_executable(online_camera_calibration_node
  src/node/camera_pipeline.cpp
  src/node/debug_image_overlay.cpp
  src/node/main.cpp
  src/node/online_calibration_node.cpp
  src/node/ros_conversions.cpp
  src/node/status_reporter.cpp)
target_link_libraries(online_camera_calibration_node
  ${PROJECT_NAME}_core
  opencv_imgproc
  rclcpp::rclcpp
  tf2::tf2
  tf2_ros::tf2_ros
  ${diagnostic_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${tf2_msgs_TARGETS}
  ${visualization_msgs_TARGETS})
target_compile_options(online_camera_calibration_node PRIVATE ${warning_options})
ament_target_dependencies(online_camera_calibration_node rpp_camera_msgs rpp_camera_shm image_transport)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}_core
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS online_camera_calibration_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 OpenCV)
ament_package()
