# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.8)
project(generic_robot_description)

find_package(ament_cmake REQUIRED)

# Helper executables used by the launch files and by robot description authors.
install(PROGRAMS
  scripts/convert_urdf.py
  scripts/env_to_colliders_node.py
  scripts/validate_contract_config.py
  DESTINATION lib/${PROJECT_NAME})

# Shell helpers sourced into a terminal to set up the DDS discovery server.
install(PROGRAMS
  scripts/setup_discovery_server.sh
  scripts/stop_discovery_server.sh
  DESTINATION share/${PROJECT_NAME}/scripts)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  # The copyright linter is skipped because it does not recognise the SPDX
  # header format used by this repository. Headers are checked in review.
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
  ament_add_pytest_test(test_environment_config test/test_environment_config.py)
  ament_add_pytest_test(test_env_to_colliders test/test_env_to_colliders.py)
endif()

ament_package()
