# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.10)
project(tsdf_esdf_ros)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_geometry_mask_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tsdf_esdf_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(tsdf_esdf_cpu CONFIG REQUIRED)
find_package(rpp_camera_msgs REQUIRED)
find_package(rpp_camera_shm REQUIRED)
find_package(image_transport REQUIRED)

# The core library exposes Eigen-containing types. Match the core build's
# native Eigen alignment ABI in every ROS executable that consumes those types.
add_compile_options(-march=native -mtune=native)
add_compile_definitions(EIGEN_DONT_VECTORIZE=1 EIGEN_MAX_ALIGN_BYTES=16)

add_library(tsdf_esdf_ros_storage INTERFACE)
target_include_directories(tsdf_esdf_ros_storage INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(tsdf_esdf_ros_storage INTERFACE tsdf_esdf::tsdf_esdf_core)
ament_target_dependencies(tsdf_esdf_ros_storage INTERFACE tsdf_esdf_msgs)

add_executable(tsdf_esdf_snapshot_provider
  src/snapshot_provider_node.cpp)
target_link_libraries(tsdf_esdf_snapshot_provider tsdf_esdf_ros_storage)
ament_target_dependencies(tsdf_esdf_snapshot_provider
  rclcpp sensor_msgs std_srvs tf2_ros tsdf_esdf_msgs rpp_camera_msgs rpp_camera_shm image_transport)

add_executable(tsdf_esdf_field_stream
  src/field_stream_node.cpp)
target_link_libraries(tsdf_esdf_field_stream
  tsdf_esdf_ros_storage
  tsdf_esdf::tsdf_esdf_tsdf
  tsdf_esdf::tsdf_esdf_esdf
  tsdf_esdf::tsdf_esdf_snapshot)
ament_target_dependencies(tsdf_esdf_field_stream
  rclcpp geometry_msgs robot_geometry_mask_msgs tsdf_esdf_msgs)

add_executable(tsdf_esdf_esdf_consumer_node
  src/esdf_consumer_node.cpp)
target_link_libraries(tsdf_esdf_esdf_consumer_node
  tsdf_esdf_ros_storage
  tsdf_esdf::tsdf_esdf_esdf)
ament_target_dependencies(tsdf_esdf_esdf_consumer_node rclcpp std_msgs tsdf_esdf_msgs)

add_executable(tsdf_esdf_mesh_node
  src/mesh_node.cpp)
target_link_libraries(tsdf_esdf_mesh_node
  tsdf_esdf_ros_storage
  tsdf_esdf::tsdf_esdf_surface)
ament_target_dependencies(tsdf_esdf_mesh_node rclcpp tsdf_esdf_msgs)

add_executable(tsdf_esdf_mesh_visualizer
  src/mesh_to_marker_node.cpp)
target_link_libraries(tsdf_esdf_mesh_visualizer tsdf_esdf_ros_storage)
ament_target_dependencies(tsdf_esdf_mesh_visualizer
  rclcpp geometry_msgs visualization_msgs tsdf_esdf_msgs)

add_executable(tsdf_esdf_field_visualizer
  src/field_visualizer_node.cpp)
target_link_libraries(tsdf_esdf_field_visualizer tsdf_esdf_ros_storage yaml-cpp)
ament_target_dependencies(tsdf_esdf_field_visualizer
  rclcpp geometry_msgs std_msgs visualization_msgs tsdf_esdf_msgs)

add_executable(tsdf_esdf_point_cloud
  src/esdf_point_cloud_node.cpp)
target_link_libraries(tsdf_esdf_point_cloud tsdf_esdf_ros_storage)
ament_target_dependencies(tsdf_esdf_point_cloud
  rclcpp sensor_msgs tsdf_esdf_msgs)

if(BUILD_TESTING)
  find_package(ament_cmake_clang_format REQUIRED)
  find_package(ament_cmake_flake8 REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_pep257 REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)

  ament_clang_format(CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/.clang-format")
  ament_flake8(MAX_LINE_LENGTH 100)
  ament_lint_cmake()
  ament_pep257()
  ament_xmllint()

  find_package(ament_cmake_gtest QUIET)
  if(ament_cmake_gtest_FOUND)
    ament_add_gtest(field_instance_id_test
      test/field_instance_id_test.cpp)
    if(TARGET field_instance_id_test)
      target_include_directories(field_instance_id_test PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include)
    endif()
    ament_add_gtest(product_storage_validation_test
      test/product_storage_validation_test.cpp)
    if(TARGET product_storage_validation_test)
      target_link_libraries(product_storage_validation_test
        tsdf_esdf_ros_storage
        tsdf_esdf::tsdf_esdf_snapshot
        tsdf_esdf::tsdf_esdf_surface)
    endif()
    ament_add_gtest(product_serialization_test
      test/product_serialization_test.cpp)
    if(TARGET product_serialization_test)
      ament_target_dependencies(product_serialization_test rclcpp tsdf_esdf_msgs)
    endif()
    ament_add_gtest(input_mapping_test
      test/input_mapping_test.cpp)
    if(TARGET input_mapping_test)
      target_link_libraries(input_mapping_test
        tsdf_esdf_ros_storage
        tsdf_esdf::tsdf_esdf_core)
      ament_target_dependencies(input_mapping_test tsdf_esdf_msgs)
    endif()
    ament_add_gtest(field_stream_runtime_test
      test/field_stream_runtime_test.cpp)
    if(TARGET field_stream_runtime_test)
      target_link_libraries(field_stream_runtime_test
        tsdf_esdf_ros_storage
        tsdf_esdf::tsdf_esdf_snapshot
        tsdf_esdf::tsdf_esdf_surface)
      ament_target_dependencies(field_stream_runtime_test tsdf_esdf_msgs)
    endif()
    ament_add_gtest(snapshot_manifest_contract_test
      test/snapshot_manifest_contract_test.cpp)
    if(TARGET snapshot_manifest_contract_test)
      target_link_libraries(snapshot_manifest_contract_test tsdf_esdf_ros_storage)
      ament_target_dependencies(snapshot_manifest_contract_test tsdf_esdf_msgs)
    endif()
    ament_add_gtest(esdf_consumer_test
      test/esdf_consumer_test.cpp)
    if(TARGET esdf_consumer_test)
      target_link_libraries(esdf_consumer_test
        tsdf_esdf_ros_storage
        tsdf_esdf::tsdf_esdf_esdf)
      ament_target_dependencies(esdf_consumer_test tsdf_esdf_msgs)
    endif()
    ament_add_gtest(field_visualizer_test
      test/field_visualizer_test.cpp)
    if(TARGET field_visualizer_test)
      target_link_libraries(field_visualizer_test tsdf_esdf_ros_storage)
      ament_target_dependencies(field_visualizer_test tsdf_esdf_msgs)
    endif()
    ament_add_gtest(mesh_consumer_test
      test/mesh_consumer_test.cpp)
    if(TARGET mesh_consumer_test)
      target_link_libraries(mesh_consumer_test
        tsdf_esdf_ros_storage
        tsdf_esdf::tsdf_esdf_surface)
      ament_target_dependencies(mesh_consumer_test tsdf_esdf_msgs)
    endif()
    ament_add_gtest(mesh_marker_test
      test/mesh_marker_test.cpp)
    if(TARGET mesh_marker_test)
      target_link_libraries(mesh_marker_test tsdf_esdf_ros_storage)
      ament_target_dependencies(mesh_marker_test
        geometry_msgs visualization_msgs tsdf_esdf_msgs)
    endif()
    ament_add_gtest(robot_mask_history_test
      test/robot_mask_history_test.cpp)
    if(TARGET robot_mask_history_test)
      target_link_libraries(robot_mask_history_test tsdf_esdf_ros_storage)
      ament_target_dependencies(robot_mask_history_test robot_geometry_mask_msgs)
    endif()
    ament_add_gtest(live_capture_acceptance_test
      test/live_capture_acceptance_test.cpp)
    if(TARGET live_capture_acceptance_test)
      target_link_libraries(live_capture_acceptance_test tsdf_esdf_ros_storage)
      ament_target_dependencies(live_capture_acceptance_test tsdf_esdf_msgs)
    endif()
    ament_add_gtest(ros_message_mapping_test
      test/ros_message_mapping_test.cpp)
    if(TARGET ros_message_mapping_test)
      target_link_libraries(ros_message_mapping_test tsdf_esdf_ros_storage)
      ament_target_dependencies(ros_message_mapping_test tsdf_esdf_msgs sensor_msgs)
    endif()
    ament_add_gtest(live_capture_cohort_test
      test/live_capture_cohort_test.cpp)
    if(TARGET live_capture_cohort_test)
      target_link_libraries(live_capture_cohort_test tsdf_esdf_ros_storage)
      ament_target_dependencies(live_capture_cohort_test tsdf_esdf_msgs)
    endif()
    ament_add_gtest(live_camera_configuration_test
      test/live_camera_configuration_test.cpp)
    if(TARGET live_camera_configuration_test)
      target_link_libraries(live_camera_configuration_test tsdf_esdf_ros_storage)
    endif()
    ament_add_gtest(live_product_completeness_test
      test/live_product_completeness_test.cpp)
    if(TARGET live_product_completeness_test)
      target_link_libraries(live_product_completeness_test tsdf_esdf_ros_storage)
      ament_target_dependencies(live_product_completeness_test tsdf_esdf_msgs)
    endif()
    ament_add_gtest(bounded_camera_queue_test
      test/bounded_camera_queue_test.cpp)
    if(TARGET bounded_camera_queue_test)
      target_link_libraries(bounded_camera_queue_test tsdf_esdf_ros_storage)
    endif()
    ament_add_gtest(asynchronous_camera_matcher_test
      test/asynchronous_camera_matcher_test.cpp)
    if(TARGET asynchronous_camera_matcher_test)
      target_link_libraries(asynchronous_camera_matcher_test tsdf_esdf_ros_storage)
    endif()
    ament_add_gtest(tf2_validation_test
      test/tf2_validation_test.cpp)
    if(TARGET tf2_validation_test)
      target_link_libraries(tf2_validation_test tsdf_esdf_ros_storage)
      ament_target_dependencies(tf2_validation_test tsdf_esdf_msgs geometry_msgs)
    endif()
    ament_add_gtest(tsdf_runtime_integration_test
      test/tsdf_runtime_integration_test.cpp)
    if(TARGET tsdf_runtime_integration_test)
      target_link_libraries(tsdf_runtime_integration_test
        tsdf_esdf_ros_storage
        tsdf_esdf::tsdf_esdf_core
        tsdf_esdf::tsdf_esdf_tsdf
        tsdf_esdf::tsdf_esdf_esdf
        tsdf_esdf::tsdf_esdf_snapshot
        tsdf_esdf::tsdf_esdf_surface)
      ament_target_dependencies(tsdf_runtime_integration_test tsdf_esdf_msgs)
    endif()
  endif()
endif()

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE)
install(DIRECTORY rviz DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(TARGETS
  tsdf_esdf_ros_storage
  tsdf_esdf_snapshot_provider
  tsdf_esdf_field_stream
  tsdf_esdf_esdf_consumer_node
  tsdf_esdf_mesh_node
  tsdf_esdf_field_visualizer
  tsdf_esdf_mesh_visualizer
  tsdf_esdf_point_cloud
  EXPORT tsdf_esdf_rosTargets
  RUNTIME DESTINATION lib/${PROJECT_NAME})
ament_export_targets(tsdf_esdf_rosTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp sensor_msgs geometry_msgs std_msgs
  std_srvs visualization_msgs tf2_ros robot_geometry_mask_msgs
  tsdf_esdf_cpu tsdf_esdf_msgs)
ament_package()
