# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.8)
project(franka_continuous_gripper)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Franka 0.19.0 REQUIRED)
find_package(franka_continuous_gripper_msgs REQUIRED)
find_package(franka_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_library(gripper_command_worker
  src/gripper_command_worker.cpp
)
target_include_directories(gripper_command_worker PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_library(franka_gripper_backend
  src/libfranka_gripper_backend.cpp
)
target_include_directories(franka_gripper_backend PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(franka_gripper_backend PUBLIC Franka::Franka)

add_executable(franka_continuous_gripper_node
  src/franka_gripper_controller_node.cpp
  src/main.cpp
)
target_include_directories(franka_continuous_gripper_node PRIVATE include)
target_link_libraries(franka_continuous_gripper_node
  gripper_command_worker
  franka_gripper_backend
)
ament_target_dependencies(franka_continuous_gripper_node
  franka_continuous_gripper_msgs
  franka_msgs
  rclcpp
  rclcpp_action
  sensor_msgs
  std_msgs
  std_srvs
)

install(
  TARGETS gripper_command_worker franka_gripper_backend
  EXPORT export_gripper_command_worker
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib
)
install(TARGETS franka_continuous_gripper_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_gripper_command_worker HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(Franka)

ament_package()
