# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.22)
project(rpp_render_publisher)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(image_transport REQUIRED)
find_package(pybind11_vendor REQUIRED)
find_package(pybind11 REQUIRED)
find_package(Python3 COMPONENTS Interpreter Development REQUIRED)

add_library(render_image_publisher SHARED src/render_image_publisher.cpp)
target_include_directories(render_image_publisher PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(render_image_publisher rclcpp sensor_msgs image_transport)

pybind11_add_module(rpp_render_publisher_py src/python_module.cpp)
set_target_properties(rpp_render_publisher_py PROPERTIES OUTPUT_NAME rpp_render_publisher)
target_link_libraries(rpp_render_publisher_py PRIVATE render_image_publisher)

set(RPP_PYTHON_INSTALL_DIR lib/python${Python3_VERSION_MAJOR}.${Python3_VERSION_MINOR}/site-packages)

install(TARGETS render_image_publisher
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS rpp_render_publisher_py DESTINATION ${RPP_PYTHON_INSTALL_DIR})
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(rclcpp sensor_msgs image_transport)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_publish test/test_publish.py
    APPEND_ENV PYTHONPATH=${CMAKE_BINARY_DIR}/${RPP_PYTHON_INSTALL_DIR}
    TIMEOUT 120)
endif()

ament_package()
