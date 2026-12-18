<!-- Copyright (C) 2026 Intel Corporation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Dependencies: fr3-vla

This file lists the packages of this repository and the dependencies their `package.xml`,
`CMakeLists.txt` and the Pi0.5 inference requirements declare, with the version each was
verified with and its license. Verified with ROS 2 Jazzy on Ubuntu 24.04 (noble), in the
RPP `rpp-sim-dev` devcontainer; the inference packages are pinned in
`requirements-pi05.lock`.

## Packages in this repository

| Package | Version | License |
| --- | --- | --- |
| fr3_vla | 0.1.0 | Apache-2.0 |
| franka_fr3_arm_controllers | 0.2.0 | Apache-2.0 (derived from Franka Robotics, see its NOTICE) |

## ROS 2 packages

Installed from the ROS 2 Jazzy binary packages (`ros-jazzy-*`).

| Dependency | Version | License | Used by |
| --- | --- | --- | --- |
| ament_cmake | 2.5.6 | Apache-2.0 | franka_fr3_arm_controllers (build tool) |
| ament_index_python | 1.8.4 | Apache-2.0 | fr3_vla (configuration paths) |
| controller_interface | 4.48.1 | Apache-2.0 | franka_fr3_arm_controllers |
| controller_manager | 4.48.1 | Apache-2.0 | franka_fr3_arm_controllers (spawner) |
| controller_manager_msgs | 4.48.1 | BSD-3-Clause | fr3_vla (controller switching) |
| hardware_interface | 4.48.1 | Apache-2.0 | franka_fr3_arm_controllers |
| launch | 3.4.12 | Apache-2.0 | franka_fr3_arm_controllers (spawn launch) |
| launch_ros | 0.26.13 | Apache-2.0 | franka_fr3_arm_controllers (spawn launch) |
| pluginlib | 5.4.6 | BSD-3-Clause | franka_fr3_arm_controllers |
| rclcpp | 28.1.22 | Apache-2.0 | franka_fr3_arm_controllers |
| rclcpp_lifecycle | 28.1.22 | Apache-2.0 | franka_fr3_arm_controllers |
| rclpy | 7.1.12 | Apache-2.0 | fr3_vla |
| ros2action | 0.32.13 | Apache-2.0 | fr3_vla (FCI error recovery through the CLI) |
| ros2controlcli | 4.48.1 | Apache-2.0 | fr3_vla (hardware component state through the CLI) |
| sensor_msgs | 5.3.8 | Apache-2.0 | both packages |
| std_msgs | 5.3.8 | Apache-2.0 | fr3_vla |
| std_srvs | 5.3.8 | Apache-2.0 | fr3_vla |

## Packages from other components and external repositories

First-party RPP components live alongside this package under `rpp/`; external
third-party revisions are pinned in `deployment/runtime.sources.yaml` and
imported into `rpp/third_party/`.

| Dependency | Version | License | Repository | Used by |
| --- | --- | --- | --- | --- |
| franka_continuous_gripper_msgs | 0.1.0 | Apache-2.0 | `robot-descriptions/robot-panda-umi` | fr3_vla (gripper state) |
| franka_msgs | 3.5.2 | Apache-2.0 | `third_party/franka-ros2` | fr3_vla (ErrorRecovery action) |

## System packages

| Dependency | Ubuntu package and version | License | Used by |
| --- | --- | --- | --- |
| Eigen 3 (`eigen`) | libeigen3-dev 3.4.0-4build0.1 | MPL-2.0 | franka_fr3_arm_controllers |
| NumPy (`python3-numpy`) | python3-numpy 1:1.26.4+ds-6ubuntu1 | BSD-3-Clause | fr3_vla |
| OpenCV (`python3-opencv`) | python3-opencv 4.6.0+dfsg-13.1ubuntu1 | Apache-2.0 | fr3_vla (image decoding) |
| Rich (`python3-rich`) | python3-rich 13.7.1-1 | MIT | fr3_vla (operator panel) |
| PyYAML (`python3-yaml`) | python3-yaml 6.0.1-2build2 | MIT | fr3_vla (configuration) |

## Pi0.5 inference packages

The runtime runs with an interpreter that has these packages, installed with hash
verification from `requirements-pi05.lock` (generated with `uv pip compile` from
`requirements-pi05.in`, Python 3.12, x86_64). The lock file also pins their transitive
dependencies.

| Dependency | Version | License |
| --- | --- | --- |
| physicalai | 0.1.1 | Apache-2.0 |
| openvino | 2026.1.0 | Apache-2.0 |
| openvino-tokenizers | 2026.1.0.0 | Apache-2.0 |
| torch (CPU wheel, training-compatible image resize) | 2.10.0+cpu | BSD-3-Clause |
| numpy | 2.2.6 | BSD-3-Clause |
| opencv-python-headless | 4.13.0.92 | MIT (OpenCV itself is Apache-2.0) |
| rich | 15.0.0 | MIT |
| PyYAML | 6.0.3 | MIT |
| setuptools | 79.0.1 | MIT |

## License summary

| License | Dependencies |
| --- | --- |
| Apache-2.0 | 21 |
| BSD-3-Clause | 5 |
| MIT | 6 |
| MPL-2.0 | 1 |
