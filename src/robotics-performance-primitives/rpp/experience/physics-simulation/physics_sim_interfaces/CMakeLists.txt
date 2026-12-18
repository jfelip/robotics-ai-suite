# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.8)
project(physics_sim_interfaces)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ContactInfo.msg"
  "msg/DragCommand.msg"
  "msg/SimulationLink.msg"
  "msg/SimulationObject.msg"
  "msg/SimulationState.msg"
  "msg/SimulationStatus.msg"
  DEPENDENCIES geometry_msgs std_msgs
)

ament_python_install_package(physics_sim_scene)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_scene_config test/test_scene_config.py)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
