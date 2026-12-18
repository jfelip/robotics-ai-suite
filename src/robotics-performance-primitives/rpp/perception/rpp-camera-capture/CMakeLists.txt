# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.22)
project(rpp_camera_capture LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(realsense2 REQUIRED)
find_package(rpp_camera_msgs REQUIRED)
find_package(rpp_camera_shm REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(camera_capture_node src/camera_capture_node.cpp)
target_include_directories(camera_capture_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
ament_target_dependencies(camera_capture_node
  geometry_msgs
  rcl_interfaces
  rclcpp
  rpp_camera_msgs
  rpp_camera_shm
  sensor_msgs
  tf2
  tf2_ros
)
target_link_libraries(camera_capture_node
  realsense2::realsense2
  rpp_camera_shm::rpp_camera_shm
)

install(TARGETS camera_capture_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_gtest(test_usb_camera test/test_usb_camera.cpp)
  target_include_directories(test_usb_camera PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
  ament_target_dependencies(test_usb_camera
    rclcpp
    rpp_camera_msgs
    rpp_camera_shm
    sensor_msgs
  )
  target_link_libraries(test_usb_camera rpp_camera_shm::rpp_camera_shm)

  ament_add_pytest_test(test_capture_launch test/test_capture_launch.py)
endif()

ament_export_dependencies(rclcpp rpp_camera_msgs rpp_camera_shm)
ament_package()
