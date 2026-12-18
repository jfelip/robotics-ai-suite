# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.5)
project(policy_execution_guardrails_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  # Messages
  "msg/ConstraintInfluence.msg"
  "msg/ConstraintInfluenceArray.msg"
  # Services
  "srv/AddCollisionConstraint.srv"
  "srv/RemoveCollisionConstraint.srv"
  "srv/UpdateCollisionPose.srv"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_package()
