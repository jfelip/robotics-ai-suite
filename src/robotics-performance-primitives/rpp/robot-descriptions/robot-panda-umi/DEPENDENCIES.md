<!-- Copyright (C) 2026 Intel Corporation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Dependencies: robot-panda-umi

This file lists the packages of this repository, the external dependencies that their `package.xml` and `CMakeLists.txt` declare, the version each was verified against, and the license of each dependency. Versions and licenses come from the installed ROS 2 Jazzy metadata, the RPP repository that defines a package, the Debian copyright files of the system Python packages, or the upstream project.

Verified against ROS 2 Jazzy on Ubuntu 24.04 (noble), in the `rpp-sim-dev` devcontainer, which installs libfranka from the control image into `/opt/franka`.

## Packages in this repository

| Package | Version | License |
| --- | --- | --- |
| franka_continuous_gripper | 0.1.0 | Apache-2.0 |
| franka_continuous_gripper_msgs | 0.1.0 | Apache-2.0 |
| panda_umi_description | 1.0.0 | Apache-2.0 |

## External dependencies

| Dependency | Kind | Version | License | Declared by | Source of version and license |
| --- | --- | --- | --- | --- | --- |
| action_msgs | ROS 2 package | 2.0.4 | Apache License 2.0 | panda_umi_description | installed ROS 2 Jazzy metadata |
| admittance_controller | ROS 2 package | 4.42.1 | Apache License 2.0 | panda_umi_description | installed ROS 2 Jazzy metadata |
| ament_cmake | ROS 2 package | 2.5.6 | Apache License 2.0 | franka_continuous_gripper, franka_continuous_gripper (CMake), franka_continuous_gripper_msgs, franka_continuous_gripper_msgs (CMake), panda_umi_description, panda_umi_description (CMake), panda_umi_moveit_config, panda_umi_moveit_config (CMake) | installed ROS 2 Jazzy metadata |
| ament_index_python | ROS 2 package | 1.8.4 | Apache License 2.0 | panda_umi_description | installed ROS 2 Jazzy metadata |
| builtin_interfaces | ROS 2 package | 2.0.4 | Apache License 2.0 | franka_continuous_gripper_msgs, franka_continuous_gripper_msgs (CMake) | installed ROS 2 Jazzy metadata |
| controller_manager | ROS 2 package | 4.48.1 | Apache License 2.0 | panda_umi_description | installed ROS 2 Jazzy metadata |
| controller_manager_msgs | ROS 2 package | 4.48.1 | BSD | panda_umi_description | installed ROS 2 Jazzy metadata |
| cv_bridge | ROS 2 package | 4.1.0 | Apache License 2.0 and BSD (both declared) | panda_umi_description | installed ROS 2 Jazzy metadata |
| force_torque_sensor_broadcaster | ROS 2 package | 4.42.1 | Apache License 2.0 | panda_umi_description | installed ROS 2 Jazzy metadata |
| forward_command_controller | ROS 2 package | 4.42.1 | Apache License 2.0 | panda_umi_description | installed ROS 2 Jazzy metadata |
| franka_description | RPP package (workspace) | 2.9.0 | Apache 2.0 | panda_umi_description | defined at `rpp/third_party/franka_description` |
| franka_fr3_arm_controllers | RPP package (workspace) | 0.2.0 | Apache-2.0 | panda_umi_description | defined at `rpp/motion/fr3-vla/src/franka_fr3_arm_controllers` |
| franka_hardware | RPP package (workspace) | 3.5.2 | Apache 2.0 | panda_umi_description | defined at `rpp/third_party/franka-ros2/franka_hardware` |
| franka_msgs | RPP package (workspace) | 3.5.2 | Apache 2.0 | franka_continuous_gripper, franka_continuous_gripper (CMake), panda_umi_description | defined at `rpp/third_party/franka-ros2/franka_msgs` |
| franka_robot_state_broadcaster | RPP package (workspace) | 3.5.2 | Apache 2.0 | panda_umi_description | defined at `rpp/third_party/franka-ros2/franka_robot_state_broadcaster` |
| generic_robot_description | RPP package (workspace) | 0.1.0 | Apache-2.0 | panda_umi_description | defined at `rpp/infra/generic-robot-description` |
| image_transport | ROS 2 package | 5.1.8 | BSD | panda_umi_description | installed ROS 2 Jazzy metadata |
| joint_state_broadcaster | ROS 2 package | 4.42.1 | Apache License 2.0 | panda_umi_description | installed ROS 2 Jazzy metadata |
| joint_state_publisher | ROS 2 package | 2.4.3 | BSD | panda_umi_description | installed ROS 2 Jazzy metadata |
| joint_trajectory_controller | ROS 2 package | 4.42.1 | Apache License 2.0 | panda_umi_description | installed ROS 2 Jazzy metadata |
| kinematics_interface_kdl | ROS 2 package | 1.7.1 | Apache License 2.0 | panda_umi_description | installed ROS 2 Jazzy metadata |
| launch | ROS 2 package | 3.4.12 | Apache License 2.0 | panda_umi_description | installed ROS 2 Jazzy metadata |
| launch_ros | ROS 2 package | 0.26.13 | Apache License 2.0 | panda_umi_description | installed ROS 2 Jazzy metadata |
| libfranka | upstream project | 0.20.4 installed (minimum `find_package(Franka 0.19.0)`) | Apache-2.0 | franka_continuous_gripper (CMake) | frankarobotics/libfranka LICENSE (verified upstream); version from the devcontainer install; upstream main is 0.21.3 |
| lifecycle_msgs | ROS 2 package | 2.0.4 | Apache License 2.0 | panda_umi_description | installed ROS 2 Jazzy metadata |
| mock_components | ros2_control project | not installed in verification container | Apache-2.0 | panda_umi_description (`mock_components/GenericSystem` plugin, fake hardware) | ros2_control project licence (verified upstream); package manifest not retrieved, verify on install |
| moveit_configs_utils | ROS 2 package | 2.12.4 | BSD-3-Clause | panda_umi_moveit_config | installed ROS 2 Jazzy metadata |
| moveit_kinematics | ROS 2 package | 2.12.4 | BSD-3-Clause | panda_umi_moveit_config | installed ROS 2 Jazzy metadata |
| moveit_planners | ROS 2 package | 2.12.4 | BSD-3-Clause | panda_umi_moveit_config | installed ROS 2 Jazzy metadata |
| moveit_ros_move_group | ROS 2 package | 2.12.4 | BSD-3-Clause | panda_umi_moveit_config | installed ROS 2 Jazzy metadata |
| moveit_simple_controller_manager | ROS 2 package | 2.12.4 | BSD-3-Clause | panda_umi_moveit_config | installed ROS 2 Jazzy metadata |
| numpy (python3-numpy) | system Python package | 1.26.4 | BSD-3-Clause | panda_umi_description | Debian copyright file in the verification container |
| OpenCV Python (python3-opencv) | system Python package | 4.6.0 | Apache-2.0 AND BSD-3-Clause | panda_umi_description | Debian copyright file in the verification container |
| physics_sim | RPP package (workspace) | 0.0.0 | Apache-2.0 | panda_umi_description | defined at `rpp/experience/physics-simulation/physics_sim` |
| policy_execution_guardrails | RPP package (workspace) | 0.1.0 | Apache-2.0 | panda_umi_description | defined at `rpp/motion/policy-execution-guardrails/policy_execution_guardrails` |
| PyYAML (python3-yaml) | system Python package | 6.0.1 | MIT | panda_umi_description | Debian copyright file in the verification container |
| rclcpp | ROS 2 package | 28.1.22 | Apache License 2.0 | franka_continuous_gripper, franka_continuous_gripper (CMake) | installed ROS 2 Jazzy metadata |
| rclcpp_action | ROS 2 package | 28.1.22 | Apache License 2.0 | franka_continuous_gripper, franka_continuous_gripper (CMake) | installed ROS 2 Jazzy metadata |
| rclpy | ROS 2 package | 7.1.12 | Apache License 2.0 | panda_umi_description | installed ROS 2 Jazzy metadata |
| realsense2_description | ROS 2 package | 4.57.7 | Apache License 2.0 | panda_umi_description | installed ROS 2 Jazzy metadata (`ros-jazzy-realsense2-description`) |
| robot_state_publisher | ROS 2 package | 3.3.4 | BSD | panda_umi_description | installed ROS 2 Jazzy metadata |
| rosidl_default_generators | ROS 2 package | 1.6.1 | Apache License 2.0 | franka_continuous_gripper_msgs, franka_continuous_gripper_msgs (CMake) | installed ROS 2 Jazzy metadata |
| rosidl_default_runtime | ROS 2 package | 1.6.1 | Apache License 2.0 | franka_continuous_gripper_msgs | installed ROS 2 Jazzy metadata |
| rpp_camera_shm | RPP package (monorepo) | 0.1.0 | Apache-2.0 | panda_umi_description | defined at `rpp/infra/camera-shm/rpp_camera_shm` |
| sensor_msgs | ROS 2 package | 5.3.8 | Apache License 2.0 | franka_continuous_gripper, franka_continuous_gripper (CMake), panda_umi_description | installed ROS 2 Jazzy metadata |
| std_msgs | ROS 2 package | 5.3.8 | Apache License 2.0 | franka_continuous_gripper, franka_continuous_gripper (CMake), panda_umi_description | installed ROS 2 Jazzy metadata |
| std_srvs | ROS 2 package | 5.3.8 | Apache License 2.0 | franka_continuous_gripper, franka_continuous_gripper (CMake), panda_umi_description | installed ROS 2 Jazzy metadata |
| tf2_ros | ROS 2 package | 0.36.23 | BSD | panda_umi_description, panda_umi_moveit_config | installed ROS 2 Jazzy metadata |
| topic_tools | ROS 2 package | 1.3.4 | Apache License 2.0 | panda_umi_description | installed ROS 2 Jazzy metadata |
| xacro | ROS 2 package | 2.1.1 | BSD | panda_umi_description, panda_umi_description (CMake), panda_umi_moveit_config | installed ROS 2 Jazzy metadata |

`(CMake)` marks a `find_package` in `CMakeLists.txt`; other entries come from `package.xml`.

## License summary

| License | Dependencies |
| --- | --- |
| Apache License 2.0 | 25 |
| Apache-2.0 | 7 |
| BSD | 6 |
| BSD-3-Clause | 6 |
| Apache 2.0 | 4 |
| Apache License 2.0 and BSD (both declared) | 1 |
| Apache-2.0 AND BSD-3-Clause | 1 |
| MIT | 1 |
