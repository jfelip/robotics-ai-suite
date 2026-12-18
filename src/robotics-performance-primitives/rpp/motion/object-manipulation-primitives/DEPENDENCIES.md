<!-- Copyright (C) 2026 Intel Corporation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Dependencies: object-manipulation-primitives

This file lists the packages of this repository and the dependencies their `package.xml`
files declare, with the version each was verified with and its license. Verified with ROS 2
Jazzy on Ubuntu 24.04 (noble) and Python 3.12, in the RPP `rpp-dev` image.

## Packages in this repository

| Package | Version | License |
| --- | --- | --- |
| object_manipulation_primitives | 0.1.0 | Apache-2.0 |
| object_manipulation_primitives_rviz | 0.1.0 | Apache-2.0 |

## ROS 2 packages

Installed from the ROS 2 Jazzy binary packages (`ros-jazzy-*`).

| Dependency | Version | License | Used by |
| --- | --- | --- | --- |
| ament_cmake | 2.5.6 | Apache-2.0 | build type of both packages |
| ament_cmake_python | 2.5.6 | Apache-2.0 | installs the Python package |
| ament_index_python | 1.8.4 | Apache-2.0 | default catalog and placement area paths |
| controller_manager_msgs | 4.48.1 | BSD-3-Clause | orchestrator controller switches; panel controller states and recovery |
| geometry_msgs | 5.3.8 | Apache-2.0 | poses, wrenches, motion error |
| launch | 3.4.12 | Apache-2.0 | launch files |
| launch_ros | 0.26.13 | Apache-2.0 | launch files |
| pluginlib | 5.4.6 | BSD-3-Clause | panel plugin export |
| rcl_interfaces | 2.0.4 | Apache-2.0 | parameter services |
| rclcpp | 28.1.22 | Apache-2.0 | panel |
| rclpy | 7.1.12 | Apache-2.0 | nodes |
| rviz_common | 14.1.24 | BSD-3-Clause | panel |
| std_msgs | 5.3.8 | Apache-2.0 | action chunks, state topics |
| std_srvs | 5.3.8 | Apache-2.0 | operation, mode and hook services |
| tf2_geometry_msgs | 0.36.23 | BSD-3-Clause | track pose transforms |
| tf2_ros | 0.36.23 | BSD-3-Clause | end-effector pose |
| visualization_msgs | 5.3.8 | Apache-2.0 | RViz markers |

## RPP packages

Built from the other RPP repositories of the workspace.

| Dependency | Version | License | Repository | Used by |
| --- | --- | --- | --- | --- |
| franka_continuous_gripper_msgs | 0.1.0 | Apache-2.0 | robot-panda-umi | gripper state of the action-chunk controller |
| semantic_vision_msgs | 0.1.0 | Apache-2.0 | semantic-vision | semantic tracks |

## System packages

| Dependency | Ubuntu package and version | License | Used by |
| --- | --- | --- | --- |
| NumPy (`python3-numpy`) | python3-numpy 1:1.26.4+ds-6ubuntu1 | BSD-3-Clause | motion control, pose math |
| PyYAML (`python3-yaml`) | python3-yaml 6.0.1-2build2 | MIT | catalog and placement area files |
| Qt 5 (`qtbase5-dev`, `libqt5core5t64`, `libqt5gui5t64`, `libqt5widgets5t64`) | 5.15.13+dfsg-1ubuntu1 | LGPL-3.0-only OR GPL-2.0-only OR GPL-3.0-only | panel widgets, linked dynamically |

## License summary

| License | Dependencies |
| --- | --- |
| Apache-2.0 | 15 |
| BSD-3-Clause | 6 |
| MIT | 1 |
| LGPL-3.0-only OR GPL-2.0-only OR GPL-3.0-only | 1 |
