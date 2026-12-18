# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.16)
project(semantic_vision_ros VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(image_transport REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rpp_camera_msgs REQUIRED)
find_package(rpp_camera_shm REQUIRED)
find_package(semantic_vision_core CONFIG REQUIRED)
find_package(semantic_vision_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

get_target_property(
  OPENVINO_RUNTIME_LIBRARY
  openvino::runtime
  IMPORTED_LOCATION_RELEASE
)
if(NOT OPENVINO_RUNTIME_LIBRARY)
  get_target_property(
    OPENVINO_RUNTIME_LIBRARY
    openvino::runtime
    IMPORTED_LOCATION
  )
endif()
if(NOT OPENVINO_RUNTIME_LIBRARY)
  message(FATAL_ERROR "Unable to locate the OpenVINO runtime library")
endif()
get_filename_component(
  OPENVINO_LIBRARY_DIR
  "${OPENVINO_RUNTIME_LIBRARY}"
  DIRECTORY
)
configure_file(
  env-hooks/openvino_library_path.dsv.in
  "${CMAKE_CURRENT_BINARY_DIR}/openvino_library_path.dsv"
  @ONLY
)
configure_file(
  env-hooks/models_dir.sh.in
  "${CMAKE_CURRENT_BINARY_DIR}/models_dir.sh"
  @ONLY
)
ament_environment_hooks(
  "${CMAKE_CURRENT_BINARY_DIR}/openvino_library_path.dsv"
  "${CMAKE_CURRENT_BINARY_DIR}/models_dir.sh"
)

add_library(semantic_vision_ros_adapter
  src/semantic_surflet_rejection_renderer.cpp
  src/vision_instance_converter.cpp
)
target_include_directories(semantic_vision_ros_adapter
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(semantic_vision_ros_adapter
  PUBLIC
    semantic_vision::yolo26_core
)
ament_target_dependencies(semantic_vision_ros_adapter
  PUBLIC
    semantic_vision_msgs
    sensor_msgs
    std_msgs
)
target_compile_options(semantic_vision_ros_adapter PRIVATE
  -Wall
  -Wextra
  -Wpedantic
)

add_library(semantic_vision_node
  src/vision_infer_node.cpp
)
target_include_directories(semantic_vision_node
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(semantic_vision_node
  PUBLIC
    semantic_vision_ros_adapter
    semantic_vision::yolo26_core
)
ament_target_dependencies(semantic_vision_node
  PUBLIC
    cv_bridge
    image_transport
    rcl_interfaces
    rclcpp
    rpp_camera_msgs
    rpp_camera_shm
    semantic_vision_msgs
    sensor_msgs
    std_msgs
)
target_compile_options(semantic_vision_node PRIVATE
  -Wall
  -Wextra
  -Wpedantic
)

add_executable(vision_infer_node src/vision_infer_main.cpp)
target_link_libraries(vision_infer_node semantic_vision_node)
ament_target_dependencies(vision_infer_node image_transport rclcpp)
target_compile_options(vision_infer_node PRIVATE
  -Wall
  -Wextra
  -Wpedantic
)

add_executable(semantic_surflet_node src/semantic_surflet_node.cpp)
target_link_libraries(semantic_surflet_node
  semantic_vision_ros_adapter
  semantic_vision::yolo26_core
)
ament_target_dependencies(semantic_surflet_node
  cv_bridge
  geometry_msgs
  image_transport
  rcl_interfaces
  rclcpp
  rpp_camera_msgs
  rpp_camera_shm
  semantic_vision_msgs
  sensor_msgs
  std_msgs
)
target_compile_options(semantic_surflet_node PRIVATE
  -Wall
  -Wextra
  -Wpedantic
)

add_executable(semantic_surflet_visualizer src/semantic_surflet_visualizer.cpp)
target_link_libraries(semantic_surflet_visualizer
  semantic_vision_ros_adapter
  semantic_vision::yolo26_core
)
ament_target_dependencies(semantic_surflet_visualizer
  cv_bridge
  geometry_msgs
  rclcpp
  semantic_vision_msgs
  sensor_msgs
  std_msgs
  tf2_ros
  visualization_msgs
)
target_compile_options(semantic_surflet_visualizer PRIVATE
  -Wall
  -Wextra
  -Wpedantic
)

add_executable(
  multiview_semantic_surflet_fusion_node
  src/multiview_semantic_surflet_fusion_node.cpp
)
target_link_libraries(multiview_semantic_surflet_fusion_node
  semantic_vision::multiview_core
)
ament_target_dependencies(multiview_semantic_surflet_fusion_node
  cv_bridge
  geometry_msgs
  rclcpp
  semantic_vision_msgs
  sensor_msgs
  std_msgs
  std_srvs
  tf2_ros
  visualization_msgs
)
target_compile_options(multiview_semantic_surflet_fusion_node PRIVATE
  -Wall
  -Wextra
  -Wpedantic
)

if(BUILD_TESTING)
  find_package(ament_cmake_clang_format REQUIRED)
  find_package(ament_cmake_flake8 REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_pep257 REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)

  ament_clang_format(CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/.clang-format")
  ament_flake8(MAX_LINE_LENGTH 100)
  ament_lint_cmake()
  ament_pep257()
  ament_xmllint()

  set(SEMANTIC_VISION_TEST_MODELS_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../models/yolo26")
  if(NOT EXISTS "${SEMANTIC_VISION_TEST_MODELS_ROOT}" AND EXISTS "/opt/rpp/models/yolo26")
    set(SEMANTIC_VISION_TEST_MODELS_ROOT "/opt/rpp/models/yolo26")
  endif()

  ament_add_gtest(
    test_vision_instance_converter
    test/test_vision_instance_converter.cpp
  )
  if(TARGET test_vision_instance_converter)
    target_link_libraries(test_vision_instance_converter semantic_vision_ros_adapter)
    target_compile_definitions(test_vision_instance_converter PRIVATE
      SEMANTIC_VISION_TEST_CLASS_MANIFEST="${CMAKE_CURRENT_SOURCE_DIR}/config/class_manifests/coco80_robot_grasp.yaml"
    )
  endif()

  ament_add_gtest(
    test_semantic_surflet_rejection_renderer
    test/test_semantic_surflet_rejection_renderer.cpp
  )
  if(TARGET test_semantic_surflet_rejection_renderer)
    target_link_libraries(
      test_semantic_surflet_rejection_renderer semantic_vision_ros_adapter)
  endif()

  ament_add_gtest(
    test_vision_infer_node
    test/test_vision_infer_node.cpp
  )
  if(TARGET test_vision_infer_node)
    target_link_libraries(test_vision_infer_node semantic_vision_node)
    ament_target_dependencies(test_vision_infer_node rpp_camera_msgs rpp_camera_shm)
    target_compile_definitions(test_vision_infer_node PRIVATE
      SEMANTIC_VISION_TEST_MODELS_DIR="${SEMANTIC_VISION_TEST_MODELS_ROOT}"
      SEMANTIC_VISION_TEST_BATCH_MODELS_DIR="${SEMANTIC_VISION_TEST_MODELS_ROOT}"
      SEMANTIC_VISION_TEST_LOG_DIR="${CMAKE_CURRENT_BINARY_DIR}/test_ros_log"
      SEMANTIC_VISION_TEST_CLASS_MANIFEST="${CMAKE_CURRENT_SOURCE_DIR}/config/class_manifests/coco80_robot_grasp.yaml"
    )
  endif()

  add_test(
    NAME test_launch_contracts
    COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/test_launch_contracts.py
  )
  add_test(
    NAME test_yolo26_generation
    COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/test_yolo26_generation.py
  )
endif()

install(
  TARGETS
    semantic_vision_ros_adapter
    semantic_vision_node
    vision_infer_node
    semantic_surflet_node
    semantic_surflet_visualizer
    multiview_semantic_surflet_fusion_node
  EXPORT export_semantic_vision_ros
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_semantic_vision_ros HAS_LIBRARY_TARGET)
ament_export_dependencies(
  cv_bridge
  geometry_msgs
  image_transport
  rcl_interfaces
  rclcpp
  semantic_vision_core
  semantic_vision_msgs
  sensor_msgs
  std_msgs
  std_srvs
  tf2_ros
  visualization_msgs
)

ament_package()
