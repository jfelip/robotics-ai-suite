# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.5)
project(physics_sim)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(physics_sim_interfaces REQUIRED)

# build python
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)

# build messages
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/JointGroup.msg"
  "srv/AddBody.srv"
  "srv/AttachBody.srv"
  "srv/DetachBody.srv"
  "srv/RemoveBody.srv"
  "srv/SetBodyJoints.srv"
        "srv/SetBodyPose.srv"
  "srv/SetCamera.srv"
        DEPENDENCIES geometry_msgs sensor_msgs std_msgs
)

rosidl_get_typesupport_target(cpp_typesupport_target
        ${PROJECT_NAME} "rosidl_typesupport_cpp")

##################################
# build plugin library
##################################
add_library(${PROJECT_NAME}_hwplugin SHARED
        src/topic_based_hardware_interface.cpp
)

target_include_directories(
        ${PROJECT_NAME}_hwplugin
        PRIVATE
        include
)

ament_target_dependencies(
        ${PROJECT_NAME}_hwplugin
        hardware_interface
        pluginlib
        rclcpp
        rclcpp_action
        rclcpp_lifecycle
        sensor_msgs
        std_msgs
)

pluginlib_export_plugin_description_file(hardware_interface physics_sim.xml)

install(
        TARGETS ${PROJECT_NAME}_hwplugin
        DESTINATION lib
)
install(
        DIRECTORY include/
        DESTINATION include
)
##################################
##################################


# Install Python modules
ament_python_install_package(${PROJECT_NAME}_py)

# Install Python executables
install(PROGRAMS
  physics_sim_py/PhysicsSimulation.py
  physics_sim_py/BodySpawner.py
  physics_sim_py/simulation_to_colliders_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files, config files, mesh resources
install(DIRECTORY
  launch
  config
  meshes
  urdf
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
        find_package(ament_cmake_pytest REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
                ament_add_pytest_test(test_scene_config test/test_scene_config.py)
          ament_add_pytest_test(test_provider_contract test/test_provider_contract.py)
          ament_add_pytest_test(test_core_dependency_boundary test/test_core_dependency_boundary.py)
  ament_add_pytest_test(test_physics_engine_launch test/test_physics_engine_launch.py)
  ament_add_pytest_test(test_simulation_interfaces test/test_simulation_interfaces.py)
  ament_add_pytest_test(test_drag_controller test/test_drag_controller.py)
  ament_add_pytest_test(test_command_hold test/test_command_hold.py)
endif()

ament_export_include_directories(
        include
)

ament_export_libraries(
        ${PROJECT_NAME}_hwplugin
)
ament_export_dependencies(
        hardware_interface
        pluginlib
        rclcpp
)
ament_package()
