# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.10)
project(tsdf_esdf_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)

set(msg_files
  "msg/GridMetadata.msg"
  "msg/CameraCalibration.msg"
  "msg/ImagePayload.msg"
  "msg/CameraObservation.msg"
  "msg/CaptureProvenance.msg"
  "msg/SnapshotManifest.msg"
  "msg/TsdfProduct.msg"
  "msg/EsdfProduct.msg"
  "msg/MeshProduct.msg"
)

set(srv_files
  "srv/QueryEsdf.srv"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
  DEPENDENCIES builtin_interfaces geometry_msgs
)

if(BUILD_TESTING)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)

  ament_lint_cmake()
  ament_xmllint()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
