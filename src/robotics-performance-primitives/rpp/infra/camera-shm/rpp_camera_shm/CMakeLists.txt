# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.22)
project(rpp_camera_shm LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rpp_camera_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Threads REQUIRED)

add_library(${PROJECT_NAME} SHARED src/shared_memory_region.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME} rclcpp rpp_camera_msgs sensor_msgs)
target_link_libraries(${PROJECT_NAME} Threads::Threads)

install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
ament_python_install_package(${PROJECT_NAME})

add_executable(image_to_shm_bridge src/image_to_shm_bridge.cpp)
target_compile_features(image_to_shm_bridge PUBLIC cxx_std_17)
ament_target_dependencies(image_to_shm_bridge rclcpp rpp_camera_msgs sensor_msgs)
target_link_libraries(image_to_shm_bridge ${PROJECT_NAME})
install(TARGETS image_to_shm_bridge DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/shm_image_compressor.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME shm_image_compressor)
install(PROGRAMS scripts/image_resize_compressor.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME image_resize_compressor)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(rclcpp rpp_camera_msgs sensor_msgs Threads)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_shm_transport test/test_shm_transport.cpp)
  target_link_libraries(test_shm_transport ${PROJECT_NAME})
  ament_add_gtest(test_shm_publisher test/test_shm_publisher.cpp)
  target_link_libraries(test_shm_publisher ${PROJECT_NAME})
  ament_target_dependencies(test_shm_publisher rclcpp rpp_camera_msgs sensor_msgs)
  ament_add_pytest_test(test_shm_subscriber test/test_shm_subscriber.py)
  add_executable(shm_test_producer test/shm_test_producer.cpp)
  target_link_libraries(shm_test_producer ${PROJECT_NAME})
  ament_add_pytest_test(test_cpp_python_interop test/test_cpp_python_interop.py
    ENV SHM_TEST_PRODUCER=$<TARGET_FILE:shm_test_producer>
    TIMEOUT 40)
endif()

ament_package()
