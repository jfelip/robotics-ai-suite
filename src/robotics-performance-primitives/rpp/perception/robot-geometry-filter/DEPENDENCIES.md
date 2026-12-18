<!-- Copyright (c) 2026 Intel Corporation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Dependencies: robot-geometry-filter

This file lists the packages of this repository and the dependencies their `package.xml` and
`CMakeLists.txt` declare, with the version each was verified with and its license. Verified with
ROS 2 Jazzy on Ubuntu 24.04 (noble), in the RPP `rpp-dev` image.

## Packages in this repository

| Package                  | Version | License    |
| ------------------------ | ------- | ---------- |
| robot_geometry_mask_msgs | 0.1.0   | Apache-2.0 |
| rpp_robot_geometry_mask  | 0.1.0   | Apache-2.0 |

## ROS 2 packages

Installed from the ROS 2 Jazzy binary packages (`ros-jazzy-*`).

| Dependency                | Version | License    | Used by                                                |
| ------------------------- | ------- | ---------- | ------------------------------------------------------ |
| ament_cmake               | 2.5.6   | Apache-2.0 | build system                                           |
| builtin_interfaces        | 2.0.4   | Apache-2.0 | `DenseRobotMask` message                               |
| geometric_shapes          | 2.3.4   | BSD        | collision shapes and meshes (core library)             |
| geometry_msgs             | 5.3.8   | Apache-2.0 | `DenseRobotMask` origin, visualizer markers            |
| launch                    | 3.4.12  | Apache-2.0 | launch file                                            |
| launch_ros                | 0.26.13 | Apache-2.0 | launch file (`FindPackageShare`, nodes)                |
| rclcpp                    | 28.1.22 | Apache-2.0 | mask node and visualizer                               |
| rosidl_default_generators | 1.6.1   | Apache-2.0 | message generation (`robot_geometry_mask_msgs`)        |
| rosidl_default_runtime    | 1.6.1   | Apache-2.0 | message runtime                                        |
| sensor_msgs               | 5.3.8   | Apache-2.0 | joint states, PointCloud2                              |
| std_msgs                  | 5.3.8   | Apache-2.0 | message headers                                        |
| urdf                      | 2.10.1  | BSD        | URDF model of the collision geometry (core library)    |
| visualization_msgs        | 5.3.8   | Apache-2.0 | bounds marker                                          |
| xacro                     | 2.1.1   | BSD        | xacro expansion of the robot description (launch file) |

## Build and test tools (not needed at run time)

Installed from the ROS 2 Jazzy binary packages (`ros-jazzy-*`). They run only when
`BUILD_TESTING` is enabled.

| Dependency               | Version | License    | Used by                       |
| ------------------------ | ------- | ---------- | ----------------------------- |
| ament_cmake_clang_format | 0.17.5  | Apache-2.0 | C++ style check               |
| ament_cmake_flake8       | 0.17.5  | Apache-2.0 | Python style check            |
| ament_cmake_lint_cmake   | 0.17.5  | Apache-2.0 | CMake style check             |
| ament_cmake_pep257       | 0.17.5  | Apache-2.0 | Python docstring check        |
| ament_cmake_xmllint      | 0.17.5  | Apache-2.0 | manifest and launch XML check |

## System packages

| Dependency | Ubuntu package and version    | License | Used by                               |
| ---------- | ----------------------------- | ------- | ------------------------------------- |
| Eigen      | libeigen3-dev 3.4.0-4build0.1 | MPL-2.0 | poses and transforms (public headers) |

## License summary

| License    | Dependencies |
| ---------- | ------------ |
| Apache-2.0 | 16           |
| BSD        | 3            |
| MPL-2.0    | 1            |
