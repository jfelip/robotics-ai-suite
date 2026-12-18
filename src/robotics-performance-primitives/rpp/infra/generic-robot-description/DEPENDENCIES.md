<!-- Copyright (C) 2026 Intel Corporation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Dependencies: generic-robot-description

This file lists the packages of this repository, the external dependencies they declare (`package.xml`, Python requirements, `setup.py`/`pyproject.toml` and `CMakeLists.txt`), and the license of each dependency. Licenses come from installed package metadata, from the RPP repositories that define a package, from PyPI, or from the upstream project. Rows marked **UNKNOWN - verify** must be checked before release.

## Packages in this repository

| Package | License |
| --- | --- |
| generic_robot_description | Apache-2.0 |

## External dependencies

| Dependency | Kind | License | Declared in | Notes |
| --- | --- | --- | --- | --- |
| ament_cmake | ROS 2 package | Apache License 2.0 | CMakeLists.txt find_package, package.xml | Build dependency |
| ament_index_python | ROS 2 package | Apache License 2.0 | package.xml |  |
| ament_lint_auto | ROS 2 package | Apache License 2.0 | CMakeLists.txt find_package, package.xml | Test dependency; runs the ament linters |
| ament_lint_common | ROS 2 package | Apache License 2.0 | package.xml | Test dependency |
| controller_manager | ROS 2 package | Apache License 2.0 | package.xml | ros2_control_node and spawner |
| fastdds (Fast DDS CLI) | Tool | Apache-2.0 | Not declared | Used by setup_discovery_server.sh |
| joint_trajectory_controller | ROS 2 package | Apache License 2.0 | package.xml | Spawned per joint group |
| launch | ROS 2 package | Apache License 2.0 | package.xml | Launch system |
| launch_ros | ROS 2 package | Apache License 2.0 | package.xml | Nodes, parameter files |
| physics_sim | RPP package (monorepo) | Apache-2.0 | package.xml | Defined at `rpp/experience/physics-simulation/physics_sim`; launched, not imported |
| physics_sim_view | RPP package (monorepo) | Apache-2.0 | package.xml | Defined at `rpp/experience/physics-simulation/physics_sim_view`; render engine |
| Pillow | Python package | MIT-CMU (HPND) | Not declared; pinned 13.0.0 in deployment/images/simulation-requirements.txt | Used by convert_urdf.py |
| policy_execution_guardrails | RPP package (monorepo) | Apache-2.0 | package.xml | Defined at `rpp/motion/policy-execution-guardrails/policy_execution_guardrails`; IK node launch and collider node |
| position_controllers | ROS 2 package | Apache License 2.0 | package.xml | Spawned per joint group |
| pybullet | Python package | zlib | Not declared; pinned 3.2.7 in deployment/images/control.Dockerfile | PyBullet engine of physics_sim; not imported by this package |
| python3-numpy | Python package | BSD License | package.xml | Used by convert_urdf.py |
| python3-yaml (PyYAML) | Python package | MIT | package.xml | Contract files |
| robot_state_publisher | ROS 2 package | BSD | package.xml | Simulation robot state |
| ros2 (ros2cli) | Tool | Apache License 2.0 | Not declared | Used by convert_urdf.py (`ros2 pkg prefix`) and the launch files |
| ros_gz_bridge | ROS 2 package | Apache License 2.0 | package.xml | Only for SIMULATION.engine gazebo |
| taskset (util-linux) | Tool, optional | GPL-2.0 (COPYING) | Not declared | Only for the CPU affinity launch arguments |
| tf2_ros | ROS 2 package | BSD | package.xml | Static transform of the ESDF frame |
| trimesh | Python package | MIT | Not declared; pinned 5.2.0 in deployment/images/simulation-requirements.txt | Used by convert_urdf.py |
| velocity_controllers | ROS 2 package | Apache License 2.0 | package.xml | Spawned per joint group |
| xacro | ROS 2 package | BSD | package.xml | The xacro command renders the robot description; robot_ik.launch.py imports it for ik_urdf_xacro_args |

## License summary

| License | Dependencies |
| --- | --- |
| Apache License 2.0 | 12 |
| Apache-2.0 | 4 |
| BSD | 3 |
| MIT | 2 |
| BSD License | 1 |
| GPL-2.0 (COPYING) | 1 |
| MIT-CMU (HPND) | 1 |
| zlib | 1 |

Unresolved entries: 0.
