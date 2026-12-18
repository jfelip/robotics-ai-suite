<!-- Copyright (C) 2026 Intel Corporation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Dependencies: physics-simulation

This file lists the packages of this repository, the external dependencies they declare (`package.xml`, Python requirements, `setup.py`/`pyproject.toml` and `CMakeLists.txt`), and the license of each dependency. Licenses come from installed package metadata, from the RPP repositories that define a package, from PyPI, or from the upstream project. Rows marked **UNKNOWN - verify** must be checked before release.

## Packages in this repository

| Package | License |
| --- | --- |
| physics_sim | Apache-2.0 |
| physics_sim_interfaces | Apache-2.0 |
| physics_sim_mujoco | Apache-2.0 |
| physics_sim_pybullet | Apache-2.0 |
| physics_sim_view | Apache-2.0 |

## External dependencies

| Dependency | Kind | License | Declared in | Notes |
| --- | --- | --- | --- | --- |
| ament_cmake | ROS 2 package | Apache License 2.0 | CMakeLists.txt find_package |  |
| ament_cmake_pytest | ROS 2 package | Apache License 2.0 | CMakeLists.txt find_package, package.xml |  |
| ament_cmake_python | ROS 2 package | Apache License 2.0 | CMakeLists.txt find_package |  |
| ament_index_python | ROS 2 package | Apache License 2.0 | package.xml |  |
| ament_lint_auto | ROS 2 package | Apache License 2.0 | CMakeLists.txt find_package, package.xml |  |
| ament_lint_common | ROS 2 package | Apache License 2.0 | package.xml |  |
| controller_manager_msgs | ROS 2 package | BSD | CMakeLists.txt find_package, package.xml |  |
| geometry_msgs | ROS 2 package | Apache License 2.0 | CMakeLists.txt find_package, package.xml |  |
| hardware_interface | ROS 2 package | Apache License 2.0 | CMakeLists.txt find_package, package.xml |  |
| launch | ROS 2 package | Apache License 2.0 | package.xml | core launch support |
| launch_ros | ROS 2 package | Apache License 2.0 | package.xml | core launch support |
| launch_testing | ROS 2 package | Apache License 2.0 | package.xml |  |
| launch_testing_ros | ROS 2 package | Apache License 2.0 | package.xml |  |
| matplotlib | Python package | Python Software Foundation License | python requirements |  |
| mujoco-core | Python package | Apache-2.0 | python requirements | pinned to `mujoco-core==4.0.1` for `physics_sim_mujoco` |
| numpy | Python package | BSD License | python requirements |  |
| physics_sim | in-repo package | Apache-2.0 | package.xml |  |
| physics_sim_interfaces | in-repo package | Apache-2.0 | package.xml | viewer-neutral world-state messages; core does not depend on physics_sim_view |
| pillow | Python package | MIT-CMU | python requirements |  |
| pluginlib | ROS 2 package | BSD | CMakeLists.txt find_package, package.xml |  |
| policy_execution_guardrails_msgs | RPP package (monorepo) | Apache-2.0 | package.xml | defined at `rpp/motion/policy-execution-guardrails/policy_execution_guardrails_msgs` |
| pybullet | Python package | zlib | python requirements |  |
| pycollada | upstream project | BSD-3-Clause | python requirements | pycollada license from upstream; verify against the installed package |
| pytest | Python package | MIT | python requirements |  |
| python3-numpy | Python package | BSD License | package.xml |  |
| python3-opencv | upstream project | Apache-2.0 | package.xml | OpenCV (Python) license from upstream; verify against the installed package |
| python3-pybullet | Python package | zlib | package.xml |  |
| python3-pytest | Python package | MIT | package.xml |  |
| python3-transforms3d | Python package | BSD license | package.xml | core URDF utilities |
| python3-yaml | Python package | MIT | package.xml |  |
| rclcpp | ROS 2 package | Apache License 2.0 | CMakeLists.txt find_package, package.xml |  |
| rclcpp_lifecycle | ROS 2 package | Apache License 2.0 | CMakeLists.txt find_package, package.xml |  |
| rclpy | ROS 2 package | Apache License 2.0 | CMakeLists.txt find_package, package.xml |  |
| rosidl_default_generators | ROS 2 package | Apache License 2.0 | CMakeLists.txt find_package, package.xml |  |
| rosidl_default_runtime | ROS 2 package | Apache License 2.0 | package.xml |  |
| rosgraph_msgs | ROS 2 package | Apache License 2.0 | package.xml | simulation clock |
| scipy | Python package | BSD License | python requirements |  |
| sensor_msgs | ROS 2 package | Apache License 2.0 | CMakeLists.txt find_package, package.xml |  |
| setuptools | Python package | MIT License | python requirements |  |
| std_msgs | ROS 2 package | Apache License 2.0 | CMakeLists.txt find_package, package.xml |  |
| std_srvs | ROS 2 package | Apache License 2.0 | package.xml | pause, reset and build services |
| tf2_ros | ROS 2 package | BSD | CMakeLists.txt find_package, package.xml |  |
| tf_utils | RPP package (monorepo) | Apache-2.0 | package.xml | defined at `rpp/infra/tf-utils` |
| transforms3d | Python package | BSD license | python requirements |  |
| trimesh | Python package | MIT License | python requirements |  |
| urdf_parser_py | system or unresolved | UNKNOWN - verify | python requirements |  |
| urdfdom_py | ROS 2 package | BSD | package.xml |  |
| viser | Python package (PyPI metadata) | MIT (PyPI) | python requirements |  |
| visualization_msgs | ROS 2 package | Apache License 2.0 | package.xml | debug markers |

## License summary

| License | Dependencies |
| --- | --- |
| Apache License 2.0 | 22 |
| Apache-2.0 | 5 |
| BSD | 4 |
| BSD License | 3 |
| MIT | 3 |
| MIT License | 2 |
| zlib | 2 |
| BSD license | 2 |
| BSD-3-Clause | 1 |
| MIT (PyPI) | 1 |
| MIT-CMU | 1 |
| Python Software Foundation License | 1 |
| UNKNOWN - verify | 1 |

Unresolved entries: 1.
