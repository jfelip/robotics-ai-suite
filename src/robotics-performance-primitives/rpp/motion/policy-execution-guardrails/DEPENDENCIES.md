<!-- Copyright (C) 2026 Intel Corporation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Dependencies: policy-execution-guardrails

This file lists the packages of this repository and the dependencies that their
`package.xml` and `CMakeLists.txt` declare, with the version each was verified with and its
license. Verified with ROS 2 Jazzy on Ubuntu 24.04 (noble), in the RPP `rpp-sim-dev`
devcontainer.

## Packages in this repository

| Package | Version | License |
| --- | --- | --- |
| policy_execution_guardrails | 0.1.0 | Apache-2.0 |
| policy_execution_guardrails_msgs | 0.1.0 | Apache-2.0 |

## ROS 2 packages

Installed from the ROS 2 Jazzy binary packages (`ros-jazzy-*`).

| Dependency | Version | License | Used by |
| --- | --- | --- | --- |
| ament_cmake | 2.5.6 | Apache-2.0 | both packages (build tool) |
| ament_index_cpp | 1.8.4 | Apache-2.0 | `package://` mesh paths of the URDF model |
| ament_index_python | 1.8.4 | Apache-2.0 | simulation_to_colliders (URDF paths) |
| controller_interface | 4.48.1 | Apache-2.0 | VelocityShapingController |
| diagnostic_msgs | 5.3.8 | Apache-2.0 | IK node diagnostics |
| eigen3_cmake_module | 0.3.1 | Apache-2.0 | CMake lookup of Eigen |
| geometry_msgs | 5.3.8 | Apache-2.0 | twist input, messages, bridge poses |
| hardware_interface | 4.48.1 | Apache-2.0 | VelocityShapingController |
| launch | 3.4.12 | Apache-2.0 | intel_peg.launch.py |
| launch_ros | 0.26.13 | Apache-2.0 | intel_peg.launch.py |
| pluginlib | 5.4.6 | BSD-3-Clause | VelocityShapingController export |
| rcl_interfaces | 2.0.4 | Apache-2.0 | Python node parameter descriptors |
| rclcpp | 28.1.22 | Apache-2.0 | IK node, controller |
| rclcpp_lifecycle | 28.1.22 | Apache-2.0 | VelocityShapingController |
| rclpy | 7.1.12 | Apache-2.0 | obstacle feeder nodes |
| realtime_tools | 3.13.0 | BSD-3-Clause | VelocityShapingController |
| rosidl_default_generators | 1.6.1 | Apache-2.0 | policy_execution_guardrails_msgs (build) |
| rosidl_default_runtime | 1.6.1 | Apache-2.0 | policy_execution_guardrails_msgs |
| ruckig | 0.9.2 | MIT | velocity_shaper |
| sensor_msgs | 5.3.8 | Apache-2.0 | joint state input |
| std_msgs | 5.3.8 | Apache-2.0 | commands, state, messages |
| std_srvs | 5.3.8 | Apache-2.0 | enable services |
| tf2 | 0.36.23 | BSD-3-Clause | ESDF frame transforms |
| tf2_ros | 0.36.23 | BSD-3-Clause | ESDF frame transforms |
| urdf | 2.10.1 | BSD-3-Clause | URDF model |
| visualization_msgs | 5.3.8 | Apache-2.0 | collision markers |

## System libraries and tools

Installed from the Ubuntu 24.04 packages; the rosdep key is in parentheses.

| Dependency | Ubuntu package and version | License | Used by |
| --- | --- | --- | --- |
| Eigen 3 (`eigen`) | libeigen3-dev 3.4.0-4build0.1 | MPL-2.0 | all C++ targets |
| FCL (`libfcl-dev`) | libfcl-dev 0.7.0-3build2 | BSD-3-Clause | collision rows |
| Assimp (`assimp-dev`) | libassimp-dev 5.3.1+ds-2build1 | BSD-3-Clause | URDF collision meshes |
| nlohmann JSON (`nlohmann-json-dev`) | nlohmann-json3-dev 3.11.3-1 | MIT | obstacle JSON, disabled pairs |
| pkg-config (`pkg-config`) | pkg-config 1.8.1-2build1 | GPL-2.0-or-later (build tool only) | CMake lookup of FCL and Assimp |
| PyYAML (`python3-yaml`) | python3-yaml 6.0.1-2build2 | MIT | obstacle feeder nodes |

## Other RPP components

These first-party components live alongside this package under `rpp/` in the
RPP monorepo.

| Dependency | Version | License | Repository | Used by |
| --- | --- | --- | --- | --- |
| tsdf_esdf_cpu | 0.1.0 | Apache-2.0 | `perception/tsdf_easd_mc_cpu` | ESDF queries |
| tsdf_esdf_msgs | 0.1.0 | Apache-2.0 | `perception/tsdf_easd_mc_cpu` | ESDF input |

## License summary

| License | Dependencies |
| --- | --- |
| Apache-2.0 | 22 |
| BSD-3-Clause | 7 |
| MIT | 3 |
| MPL-2.0 | 1 |
| GPL-2.0-or-later (build tool only, not linked) | 1 |
