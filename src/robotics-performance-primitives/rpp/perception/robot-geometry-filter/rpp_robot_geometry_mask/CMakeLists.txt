# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.8)
project(rpp_robot_geometry_mask)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometric_shapes REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_geometry_mask_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(urdf REQUIRED)
find_package(visualization_msgs REQUIRED)

# Mask-to-PointCloud2 and bounds-marker conversion, used by the visualizer.
add_library(mask_point_cloud_conversion
  src/mask_point_cloud_conversion.cpp)
target_include_directories(mask_point_cloud_conversion PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(mask_point_cloud_conversion
  robot_geometry_mask_msgs
  sensor_msgs
  visualization_msgs)

# URDF collision model and voxel rasterizer, used by the mask node.
add_library(robot_geometry_mask_core
  src/robot_collision_model.cpp
  src/voxel_mask_rasterizer.cpp)
target_include_directories(robot_geometry_mask_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(robot_geometry_mask_core Eigen3::Eigen)
ament_target_dependencies(robot_geometry_mask_core
  geometric_shapes
  urdf)

add_executable(robot_geometry_mask_visualizer
  src/robot_geometry_mask_visualizer.cpp)
target_link_libraries(robot_geometry_mask_visualizer
  mask_point_cloud_conversion)
ament_target_dependencies(robot_geometry_mask_visualizer
  rclcpp
  robot_geometry_mask_msgs
  sensor_msgs
  visualization_msgs)

add_executable(robot_geometry_mask_node
  src/robot_geometry_mask_node.cpp)
target_link_libraries(robot_geometry_mask_node
  robot_geometry_mask_core)
ament_target_dependencies(robot_geometry_mask_node
  rclcpp
  robot_geometry_mask_msgs
  sensor_msgs)

install(TARGETS mask_point_cloud_conversion robot_geometry_mask_core
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(TARGETS robot_geometry_mask_node robot_geometry_mask_visualizer
  RUNTIME DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

install(DIRECTORY
  config
  launch
  rviz
  DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  Eigen3
  geometric_shapes
  robot_geometry_mask_msgs
  sensor_msgs
  urdf
  visualization_msgs)

if(BUILD_TESTING)
  find_package(ament_cmake_clang_format REQUIRED)
  find_package(ament_cmake_flake8 REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_pep257 REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)

  ament_add_gtest(test_mask_point_cloud_conversion
    test/test_mask_point_cloud_conversion.cpp)
  target_link_libraries(test_mask_point_cloud_conversion
    mask_point_cloud_conversion)
  ament_target_dependencies(test_mask_point_cloud_conversion
    robot_geometry_mask_msgs
    sensor_msgs
    visualization_msgs)

  ament_add_gtest(test_robot_geometry_mask_core
    test/test_robot_geometry_mask_core.cpp)
  target_link_libraries(test_robot_geometry_mask_core
    robot_geometry_mask_core
    Eigen3::Eigen)
  ament_target_dependencies(test_robot_geometry_mask_core
    geometric_shapes
    urdf)

  ament_clang_format()
  ament_flake8()
  ament_lint_cmake()
  ament_pep257()
  ament_xmllint()
endif()

ament_package()
