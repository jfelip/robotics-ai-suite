<!-- Copyright (C) 2026 Intel Corporation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Dependencies: tf-utils

This file lists the packages of this repository, the external dependencies they declare (`package.xml`, Python requirements, `setup.py`/`pyproject.toml` and `CMakeLists.txt`), and the license of each dependency. Licenses come from installed package metadata, from the RPP repositories that define a package, from PyPI, or from the upstream project. Rows marked **UNKNOWN - verify** must be checked before release.

## Packages in this repository

| Package | License |
| --- | --- |
| tf_utils | Apache-2.0 |

## External dependencies

| Dependency | Kind | License | Declared in | Notes |
| --- | --- | --- | --- | --- |
| ament_cmake | ROS 2 package | Apache License 2.0 | CMakeLists.txt find_package, package.xml |  |
| ament_cmake_python | ROS 2 package | Apache License 2.0 | CMakeLists.txt find_package, package.xml |  |
| ament_lint_auto | ROS 2 package | Apache License 2.0 | CMakeLists.txt find_package, package.xml |  |
| ament_lint_common | ROS 2 package | Apache License 2.0 | package.xml |  |
| builtin_interfaces | ROS 2 package | Apache License 2.0 | package.xml |  |
| geometry_msgs | ROS 2 package | Apache License 2.0 | CMakeLists.txt find_package, package.xml |  |
| python3-numpy | Python package | BSD License | package.xml | Ubuntu 24.04 provides 1.26.4 |
| python3-transforms3d | Python package | BSD license | package.xml |  |
| rclpy | ROS 2 package | Apache License 2.0 | CMakeLists.txt find_package, package.xml |  |
| sensor_msgs | ROS 2 package | Apache License 2.0 | CMakeLists.txt find_package, package.xml |  |
| tf2_ros | ROS 2 package | BSD | CMakeLists.txt find_package, package.xml |  |

## License summary

| License | Dependencies |
| --- | --- |
| Apache License 2.0 | 8 |
| BSD | 1 |
| BSD license | 1 |
| BSD License | 1 |

Unresolved entries: 0.
