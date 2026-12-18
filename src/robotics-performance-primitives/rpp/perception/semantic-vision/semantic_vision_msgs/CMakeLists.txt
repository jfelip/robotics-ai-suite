# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.16)
project(semantic_vision_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MultiviewObjectHypothesis.msg"
  "msg/MultiviewObjectHypothesisArray.msg"
  "msg/MultiviewObjectTrack.msg"
  "msg/MultiviewObjectTrackArray.msg"
  "msg/MultiviewSurfletRef.msg"
  "msg/SemanticSurflet.msg"
  "msg/SemanticSurfletArray.msg"
  "msg/VisionInstance.msg"
  "msg/VisionInstanceArray.msg"
  DEPENDENCIES std_msgs geometry_msgs sensor_msgs builtin_interfaces
)

if(BUILD_TESTING)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)

  ament_lint_cmake()
  ament_xmllint()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
