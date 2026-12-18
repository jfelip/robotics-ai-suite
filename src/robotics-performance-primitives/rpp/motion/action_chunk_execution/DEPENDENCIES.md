<!-- Copyright (C) 2026 Intel Corporation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Dependencies: action_chunk_execution

This file lists the package of this repository and the dependencies its `package.xml`
declares, with the version each was verified with and its license. Verified with ROS 2
Jazzy on Ubuntu 24.04 (noble), in the RPP `rpp-sim-dev` devcontainer.

## Packages in this repository

| Package | Version | License |
| --- | --- | --- |
| action_chunk_executor | 1.0.0 | Apache-2.0 |

## ROS 2 packages

Installed from the ROS 2 Jazzy binary packages (`ros-jazzy-*`).

| Dependency | Version | License | Used by |
| --- | --- | --- | --- |
| controller_manager_msgs | 4.48.1 | BSD-3-Clause | controller switching |
| geometry_msgs | 5.3.8 | Apache-2.0 | twist output |
| launch | 3.4.12 | Apache-2.0 | launch file |
| launch_ros | 0.26.13 | Apache-2.0 | launch file |
| rclpy | 7.1.12 | Apache-2.0 | node |
| sensor_msgs | 5.3.8 | Apache-2.0 | joint states of the joint-velocity markers |
| std_msgs | 5.3.8 | Apache-2.0 | chunk input, joint velocity and gripper output, ready topic |
| std_srvs | 5.3.8 | Apache-2.0 | prepare, stop and enable services |
| tf2_ros | 0.36.23 | BSD-3-Clause | marker anchoring |
| visualization_msgs | 5.3.8 | Apache-2.0 | RViz markers |

`ament_python` is the build type of the package, provided by the ROS 2 tooling.

## System packages

| Dependency | Ubuntu package and version | License | Used by |
| --- | --- | --- | --- |
| NumPy (`python3-numpy`) | python3-numpy 1:1.26.4+ds-6ubuntu1 | BSD-3-Clause | action timing, rotations, kinematics |

## License summary

| License | Dependencies |
| --- | --- |
| Apache-2.0 | 8 |
| BSD-3-Clause | 3 |
