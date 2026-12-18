# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.5)
project(policy_execution_guardrails)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(controller_interface REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(PkgConfig REQUIRED)
find_package(nlohmann_json REQUIRED)
pkg_check_modules(FCL REQUIRED fcl)
pkg_check_modules(ASSIMP REQUIRED assimp)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(policy_execution_guardrails_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tsdf_esdf_cpu CONFIG REQUIRED)
find_package(tsdf_esdf_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(ruckig REQUIRED)
find_package(urdf REQUIRED)

include_directories(include)
add_library(intel_peg_core
  src/intel_peg/cbf_safety_filter.cpp
  src/intel_peg/dense_qp.cpp
  src/intel_peg/peg_controller.cpp
  src/intel_peg/fcl_collision_rows.cpp
  src/intel_peg/esdf_collision_rows.cpp
  src/intel_peg/kinematic_chain.cpp
)
target_include_directories(intel_peg_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_include_directories(intel_peg_core PRIVATE ${FCL_INCLUDE_DIRS})
set_target_properties(intel_peg_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
ament_target_dependencies(intel_peg_core tsdf_esdf_msgs)
target_link_libraries(intel_peg_core
  Eigen3::Eigen ${FCL_LIBRARIES} tsdf_esdf::tsdf_esdf_esdf)

add_library(velocity_shaper
  src/velocity_shaper.cpp
)
set_target_properties(velocity_shaper PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(velocity_shaper PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(velocity_shaper PUBLIC ruckig::ruckig)

add_library(velocity_shaping_controller SHARED
  src/velocity_shaping_controller.cpp
)
target_include_directories(velocity_shaping_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(velocity_shaping_controller velocity_shaper)
ament_target_dependencies(velocity_shaping_controller
  controller_interface
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_msgs
  std_srvs)

pluginlib_export_plugin_description_file(
  controller_interface policy_execution_guardrails_plugins.xml)

add_library(intel_peg_urdf_model
  src/intel_peg/urdf_collision_model.cpp
  src/intel_peg/attachment_state.cpp
  src/intel_peg/collision_source_model.cpp
)
target_include_directories(intel_peg_urdf_model PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_include_directories(intel_peg_urdf_model PRIVATE ${ASSIMP_INCLUDE_DIRS})
target_link_libraries(intel_peg_urdf_model Eigen3::Eigen ${ASSIMP_LIBRARIES})
ament_target_dependencies(intel_peg_urdf_model ament_index_cpp urdf)

add_executable(intel_peg_node
  src/intel_peg_node.cpp
  src/intel_peg_node/collision_services.cpp
  src/intel_peg_node/control_loop.cpp
  src/intel_peg_node/diagnostics.cpp
  src/intel_peg_node/input_handlers.cpp
  src/intel_peg_node/node_parameters.cpp
  src/intel_peg_node/trace.cpp)
target_link_libraries(intel_peg_node
  intel_peg_core intel_peg_urdf_model nlohmann_json::nlohmann_json)
ament_target_dependencies(
  intel_peg_node
  ament_index_cpp
  geometry_msgs
  diagnostic_msgs
  policy_execution_guardrails_msgs
  visualization_msgs
  rclcpp
  sensor_msgs
  tf2
  tf2_ros
  tsdf_esdf_msgs
  std_msgs
  std_srvs
  urdf)

install(TARGETS intel_peg_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})

install(TARGETS
  intel_peg_core
  intel_peg_urdf_model
  velocity_shaper
  velocity_shaping_controller
  EXPORT export_intel_peg_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY include/
  DESTINATION include)

ament_export_targets(export_intel_peg_core HAS_LIBRARY_TARGET)
ament_export_dependencies(
  Eigen3
  ament_index_cpp
  controller_interface
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  ruckig
  std_msgs
  std_srvs
  tsdf_esdf_cpu
  tsdf_esdf_msgs
  urdf)

# Install Python executables
install(PROGRAMS
  scripts/collision_constraint_loader_node.py
  DESTINATION lib/${PROJECT_NAME})

# Install launch files.
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/)

ament_package()
