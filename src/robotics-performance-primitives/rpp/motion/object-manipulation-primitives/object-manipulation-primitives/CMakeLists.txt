# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.8)
project(object_manipulation_primitives)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

# The node modules are also the executables, like ros2 run expects them.
install(PROGRAMS
  ${PROJECT_NAME}/coordinator/node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME manipulation_coordinator
)
install(PROGRAMS
  ${PROJECT_NAME}/mode_orchestrator.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME mode_orchestrator
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_mode_orchestrator test/test_mode_orchestrator.py)
  ament_add_pytest_test(test_end_effector_markers test/test_end_effector_markers.py)
endif()

ament_package()
