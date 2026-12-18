# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

# Acceptance tests of the installed rpp_robot_geometry_mask package. The release
# acceptance builds this project in the perception image against /opt/rpp and runs
# the binary; it is not part of the product repository.
cmake_minimum_required(VERSION 3.16)
project(robot_geometry_mask_acceptance LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake_gtest REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometric_shapes REQUIRED)
find_package(robot_geometry_mask_msgs REQUIRED)
find_package(rpp_robot_geometry_mask REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(urdf REQUIRED)
find_package(visualization_msgs REQUIRED)

set(RPP_GEOMETRY_MASK_TEST_DIR
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../rpp/perception/robot-geometry-filter/rpp_robot_geometry_mask/test")

ament_add_gtest(test_mask_point_cloud_conversion
  "${RPP_GEOMETRY_MASK_TEST_DIR}/test_mask_point_cloud_conversion.cpp")
target_link_libraries(test_mask_point_cloud_conversion rpp_robot_geometry_mask::mask_point_cloud_conversion)
ament_target_dependencies(test_mask_point_cloud_conversion
  robot_geometry_mask_msgs sensor_msgs visualization_msgs)

ament_add_gtest(test_robot_geometry_mask_core
  "${RPP_GEOMETRY_MASK_TEST_DIR}/test_robot_geometry_mask_core.cpp")
target_link_libraries(test_robot_geometry_mask_core rpp_robot_geometry_mask::robot_geometry_mask_core Eigen3::Eigen)
ament_target_dependencies(test_robot_geometry_mask_core geometric_shapes urdf)
