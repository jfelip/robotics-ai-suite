<!-- Copyright (C) 2026 Intel Corporation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Dependencies: workspace

This file lists the dependencies of the workspace, grouped by role. It is generated from the manifests in each component and in `deployment/`.

- **Build and run core**: needed to build and run the RPP stack. Includes the first-party components, the third-party packages they require (for example the Franka and RealSense packages), and their ROS, system, and Python dependencies.
- **Environment**: brought up by the setup scripts. Container base images, deployment and simulation Python tooling, and test and lint tooling. Licenses the user must accept are listed in [Licenses to accept](#licenses-to-accept).
- **Demo-only third-party**: packages under [rpp/third_party/](rpp/third_party/) that the core stack does not require. They are needed only for the demo environment.

Licenses come from each component's own `DEPENDENCIES.md`, from PyPI metadata, or from package metadata. Rows marked **UNKNOWN - verify** are not confirmed and must be checked before release.

## Build and run core

### First-party components and required third-party packages

| Component | Package | Version | License |
| --- | --- | --- | --- |
| [rpp/experience/physics-simulation/physics_sim](rpp/experience/physics-simulation/physics_sim/) | physics_sim | 0.0.0 | Apache-2.0 |
| [rpp/experience/physics-simulation/physics_sim_interfaces](rpp/experience/physics-simulation/physics_sim_interfaces/) | physics_sim_interfaces | 0.1.0 | Apache-2.0 |
| [rpp/experience/physics-simulation/physics_sim_mujoco](rpp/experience/physics-simulation/physics_sim_mujoco/) | physics_sim_mujoco | 0.1.0 | Apache-2.0 |
| [rpp/experience/physics-simulation/physics_sim_pybullet](rpp/experience/physics-simulation/physics_sim_pybullet/) | physics_sim_pybullet | 0.1.0 | Apache-2.0 |
| [rpp/experience/physics-simulation/physics_sim_view](rpp/experience/physics-simulation/physics_sim_view/) | physics_sim_view | 0.0.1 | Apache-2.0 |
| [rpp/experience/render-publisher/rpp_render_publisher](rpp/experience/render-publisher/rpp_render_publisher/) | rpp_render_publisher | 0.1.0 | Apache-2.0 |
| [rpp/infra/camera-shm/rpp_camera_msgs](rpp/infra/camera-shm/rpp_camera_msgs/) | rpp_camera_msgs | 0.1.0 | Apache-2.0 |
| [rpp/infra/camera-shm/rpp_camera_shm](rpp/infra/camera-shm/rpp_camera_shm/) | rpp_camera_shm | 0.1.0 | Apache-2.0 |
| [rpp/infra/generic-robot-description](rpp/infra/generic-robot-description/) | generic_robot_description | 0.1.0 | Apache-2.0 |
| [rpp/infra/tf-utils](rpp/infra/tf-utils/) | tf_utils | 0.1.0 | Apache-2.0 |
| [rpp/motion/action_chunk_execution/action_chunk_executor](rpp/motion/action_chunk_execution/action_chunk_executor/) | action_chunk_executor | 1.0.0 | Apache-2.0 |
| [rpp/motion/fr3-vla/src/fr3_vla](rpp/motion/fr3-vla/src/fr3_vla/) | fr3_vla | 0.1.0 | Apache-2.0 |
| [rpp/motion/fr3-vla/src/franka_fr3_arm_controllers](rpp/motion/fr3-vla/src/franka_fr3_arm_controllers/) | franka_fr3_arm_controllers | 0.2.0 | Apache-2.0 |
| [rpp/motion/object-manipulation-primitives/object-manipulation-primitives-rviz](rpp/motion/object-manipulation-primitives/object-manipulation-primitives-rviz/) | object_manipulation_primitives_rviz | 0.1.0 | Apache-2.0 |
| [rpp/motion/object-manipulation-primitives/object-manipulation-primitives](rpp/motion/object-manipulation-primitives/object-manipulation-primitives/) | object_manipulation_primitives | 0.1.0 | Apache-2.0 |
| [rpp/motion/policy-execution-guardrails/policy_execution_guardrails](rpp/motion/policy-execution-guardrails/policy_execution_guardrails/) | policy_execution_guardrails | 0.1.0 | Apache-2.0 |
| [rpp/motion/policy-execution-guardrails/policy_execution_guardrails_msgs](rpp/motion/policy-execution-guardrails/policy_execution_guardrails_msgs/) | policy_execution_guardrails_msgs | 0.1.0 | Apache-2.0 |
| [rpp/perception/online-camera-calibration](rpp/perception/online-camera-calibration/) | online_camera_calibration | 0.1.0 | Apache-2.0 |
| [rpp/perception/robot-geometry-filter/robot_geometry_mask_msgs](rpp/perception/robot-geometry-filter/robot_geometry_mask_msgs/) | robot_geometry_mask_msgs | 0.1.0 | Apache-2.0 |
| [rpp/perception/robot-geometry-filter/rpp_robot_geometry_mask](rpp/perception/robot-geometry-filter/rpp_robot_geometry_mask/) | rpp_robot_geometry_mask | 0.1.0 | Apache-2.0 |
| [rpp/perception/rpp-camera-capture](rpp/perception/rpp-camera-capture/) | rpp_camera_capture | 0.1.0 | Apache-2.0 |
| [rpp/perception/semantic-vision/semantic_vision_core](rpp/perception/semantic-vision/semantic_vision_core/) | semantic_vision_core | 0.1.0 | Apache-2.0 |
| [rpp/perception/semantic-vision/semantic_vision_msgs](rpp/perception/semantic-vision/semantic_vision_msgs/) | semantic_vision_msgs | 0.1.0 | Apache-2.0 |
| [rpp/perception/semantic-vision/semantic_vision_ros](rpp/perception/semantic-vision/semantic_vision_ros/) | semantic_vision_ros | 0.1.0 | Apache-2.0 |
| [rpp/perception/tsdf_easd_mc_cpu/tsdf_esdf_cpu](rpp/perception/tsdf_easd_mc_cpu/tsdf_esdf_cpu/) | tsdf_esdf_cpu | 0.1.0 | Apache-2.0 |
| [rpp/perception/tsdf_easd_mc_cpu/tsdf_esdf_msgs](rpp/perception/tsdf_easd_mc_cpu/tsdf_esdf_msgs/) | tsdf_esdf_msgs | 0.1.0 | Apache-2.0 |
| [rpp/perception/tsdf_easd_mc_cpu/tsdf_esdf_ros](rpp/perception/tsdf_easd_mc_cpu/tsdf_esdf_ros/) | tsdf_esdf_ros | 0.1.0 | Apache-2.0 |
| [rpp/robot-descriptions/robot-panda-umi/franka_continuous_gripper](rpp/robot-descriptions/robot-panda-umi/franka_continuous_gripper/) | franka_continuous_gripper | 0.1.0 | Apache-2.0 |
| [rpp/robot-descriptions/robot-panda-umi/franka_continuous_gripper_msgs](rpp/robot-descriptions/robot-panda-umi/franka_continuous_gripper_msgs/) | franka_continuous_gripper_msgs | 0.1.0 | Apache-2.0 |
| [rpp/robot-descriptions/robot-panda-umi/panda_umi_description](rpp/robot-descriptions/robot-panda-umi/panda_umi_description/) | panda_umi_description | 1.0.0 | Apache-2.0 |
| [rpp/robot-descriptions/robot-panda-umi/panda_umi_moveit_config](rpp/robot-descriptions/robot-panda-umi/panda_umi_moveit_config/) | panda_umi_moveit_config | 1.0.0 | Apache-2.0 |
| [rpp/third_party/franka-ros2/franka_hardware](rpp/third_party/franka-ros2/franka_hardware/) | franka_hardware | 3.5.2 | Apache-2.0 |
| [rpp/third_party/franka-ros2/franka_msgs](rpp/third_party/franka-ros2/franka_msgs/) | franka_msgs | 3.5.2 | Apache-2.0 |
| [rpp/third_party/franka-ros2/franka_robot_state_broadcaster](rpp/third_party/franka-ros2/franka_robot_state_broadcaster/) | franka_robot_state_broadcaster | 3.5.2 | Apache-2.0 |
| [rpp/third_party/franka-ros2/franka_semantic_components](rpp/third_party/franka-ros2/franka_semantic_components/) | franka_semantic_components | 3.5.2 | Apache-2.0 |
| [rpp/third_party/franka-ros2/realtime_tools/realtime_tools](rpp/third_party/franka-ros2/realtime_tools/realtime_tools/) | realtime_tools | 3.10.1 | 3-Clause BSD |
| [rpp/third_party/franka_description](rpp/third_party/franka_description/) | franka_description | 2.9.0 | Apache-2.0 |

### ROS 2 and system dependencies

Declared in the `package.xml` of core packages, as runtime or build dependencies. Count is the number of declarations. ROS 2 Jazzy supplies the versions.

| Dependency | Declarations | License |
| --- | --- | --- |
| ament_cmake | 59 | Apache-2.0 |
| sensor_msgs | 37 | Apache-2.0 |
| rclcpp | 32 | Apache-2.0 |
| std_msgs | 31 | Apache-2.0 |
| rclpy | 25 | Apache-2.0 |
| launch_ros | 24 | Apache-2.0 |
| geometry_msgs | 23 | Apache-2.0 |
| launch | 20 | Apache-2.0 |
| ament_index_python | 18 | Apache-2.0 |
| tf2_ros | 17 | BSD-3-Clause |
| std_srvs | 17 | Apache-2.0 |
| python3-yaml | 17 | MIT |
| xacro | 15 | BSD-3-Clause |
| builtin_interfaces | 15 | Apache-2.0 |
| rosidl_default_runtime | 14 | Apache-2.0 |
| rosidl_default_generators | 13 | Apache-2.0 |
| python3-numpy | 13 | BSD-3-Clause |
| ament_cmake_python | 13 | Apache-2.0 |
| rclcpp_lifecycle | 12 | Apache-2.0 |
| rviz2 | 11 | BSD-3-Clause |
| pluginlib | 10 | BSD-3-Clause |
| eigen | 10 | MPL-2.0 |
| rcl_interfaces | 9 | Apache-2.0 |
| hardware_interface | 9 | Apache-2.0 |
| visualization_msgs | 8 | Apache-2.0 |
| controller_manager | 8 | Apache-2.0 |
| tf2 | 7 | BSD-3-Clause |
| cv_bridge | 7 | Apache-2.0 |
| controller_manager_msgs | 7 | BSD-3-Clause |
| controller_interface | 7 | Apache-2.0 |
| rclcpp_action | 6 | Apache-2.0 ([ros2/rclcpp](https://github.com/ros2/rclcpp)) |
| python3-opencv | 6 | Apache-2.0 |
| image_transport | 6 | BSD-3-Clause ([ros-perception/image_common](https://github.com/ros-perception/image_common)) |
| tf2_msgs | 5 | BSD-3-Clause |
| robot_state_publisher | 5 | BSD-3-Clause |
| lifecycle_msgs | 5 | Apache-2.0 |
| libfranka | 5 | Apache-2.0 ([frankaemika/libfranka](https://github.com/frankaemika/libfranka)) |
| action_msgs | 5 | Apache-2.0 ([ros2/rcl_interfaces](https://github.com/ros2/rcl_interfaces)) |
| urdf | 4 | BSD-3-Clause |
| rclcpp_components | 4 | Apache-2.0 |
| libopencv-dev | 4 | Apache-2.0 |
| joint_state_publisher | 4 | BSD-3-Clause ([ros/joint_state_publisher](https://github.com/ros/joint_state_publisher)) |
| ament_python | 4 | Apache-2.0 ([ament/ament_cmake](https://github.com/ament/ament_cmake)) |
| ament_index_cpp | 4 | Apache-2.0 |
| yaml-cpp | 3 | MIT |
| tf2_geometry_msgs | 3 | BSD-3-Clause |
| rviz_common | 3 | BSD-3-Clause |
| rmw_cyclonedds_cpp | 3 | Apache-2.0 |
| moveit_simple_controller_manager | 3 | BSD-3-Clause ([ros-planning/moveit2](https://github.com/ros-planning/moveit2)) |
| moveit_ros_move_group | 3 | BSD-3-Clause ([ros-planning/moveit2](https://github.com/ros-planning/moveit2)) |
| moveit_kinematics | 3 | BSD-3-Clause ([ros-planning/moveit2](https://github.com/ros-planning/moveit2)) |
| joint_trajectory_controller | 3 | Apache-2.0 |
| joint_state_broadcaster | 3 | Apache-2.0 ([ros-controls/ros2_controllers](https://github.com/ros-controls/ros2_controllers)) |
| generate_parameter_library | 3 | BSD-3-Clause ([ros-tooling/generate_parameter_library](https://github.com/ros-tooling/generate_parameter_library)) |
| diagnostic_msgs | 3 | Apache-2.0 |
| control_msgs | 3 | BSD-3-Clause ([ros-controls/control_msgs](https://github.com/ros-controls/control_msgs)) |
| apriltag | 3 | BSD-2-Clause |
| urdfdom_py | 2 | BSD-3-Clause |
| ros2controlcli | 2 | Apache-2.0 |
| python3-transforms3d | 2 | BSD-3-Clause |
| nav_msgs | 2 | Apache-2.0 ([ros2/common_interfaces](https://github.com/ros2/common_interfaces)) |
| moveit_planners | 2 | BSD-3-Clause ([ros-planning/moveit2](https://github.com/ros-planning/moveit2)) |
| moveit_configs_utils | 2 | BSD-3-Clause ([ros-planning/moveit2](https://github.com/ros-planning/moveit2)) |
| librealsense2 | 2 | Apache-2.0 |
| libfcl-dev | 2 | BSD-3-Clause ([flexible-collision-library/fcl](https://github.com/flexible-collision-library/fcl)) |
| joint_state_publisher_gui | 2 | BSD-3-Clause ([ros/joint_state_publisher](https://github.com/ros/joint_state_publisher)) |
| forward_command_controller | 2 | Apache-2.0 ([ros-controls/ros2_controllers](https://github.com/ros-controls/ros2_controllers)) |
| diagnostic_updater | 2 | BSD-3-Clause |
| assimp-dev | 2 | BSD-3-Clause ([assimp/assimp](https://github.com/assimp/assimp)) |
| yaml_cpp_vendor | 1 | Apache-2.0 |
| velocity_controllers | 1 | Apache-2.0 |
| v4l-utils | 1 | GPL-2.0-only ([gjasny/v4l-utils](https://github.com/gjasny/v4l-utils)) |
| topic_tools | 1 | Apache-2.0 ([ros-tooling/topic_tools](https://github.com/ros-tooling/topic_tools)) |
| ruckig | 1 | MIT |
| rosgraph_msgs | 1 | Apache-2.0 |
| ros_gz_bridge | 1 | Apache-2.0 |
| ros_environment | 1 | Apache-2.0 ([ros/ros_environment](https://github.com/ros/ros_environment)) |
| ros2action | 1 | Apache-2.0 |
| ros2_control_cmake | 1 | Apache-2.0 ([ros-controls/ros2_control_cmake](https://github.com/ros-controls/ros2_control_cmake)) |
| rmw_fastrtps_cpp | 1 | Apache-2.0 |
| rmw | 1 | Apache-2.0 |
| rcutils | 1 | Apache-2.0 ([ros2/rcutils](https://github.com/ros2/rcutils)) |
| rcl | 1 | Apache-2.0 |
| qtbase5-dev | 1 | LGPL-3.0-only ([qt/qtbase](https://github.com/qt/qtbase)) |
| python_qt_binding | 1 | BSD-3-Clause |
| python3-rich | 1 | MIT ([Textualize/rich](https://github.com/Textualize/rich)) |
| python3-pybullet | 1 | zlib |
| pybind11_vendor | 1 | Apache-2.0 ([ros2/pybind11_vendor](https://github.com/ros2/pybind11_vendor)) |
| position_controllers | 1 | Apache-2.0 |
| pkg-config | 1 | GPL-2.0-only ([upstream](https://gitlab.freedesktop.org/pkg-config/pkg-config)) |
| opencv | 1 | Apache-2.0 ([opencv/opencv](https://github.com/opencv/opencv)) |
| nlohmann-json-dev | 1 | MIT ([nlohmann/json](https://github.com/nlohmann/json)) |
| mock_components | 1 | Apache-2.0 ([ros-controls/ros2_control](https://github.com/ros-controls/ros2_control)) |
| libssl-dev | 1 | Apache-2.0 |
| libqt5-widgets | 1 | LGPL-3.0-only ([qt/qtbase](https://github.com/qt/qtbase)) |
| libqt5-gui | 1 | LGPL-3.0-only ([qt/qtbase](https://github.com/qt/qtbase)) |
| libqt5-core | 1 | LGPL-3.0-only ([qt/qtbase](https://github.com/qt/qtbase)) |
| libqhull-dev | 1 | Qhull (custom permissive license) |
| libcap-dev | 1 | UNKNOWN - verify |
| libboost-dev | 1 | MIT ([boostorg/boost](https://github.com/boostorg/boost)) |
| kinematics_interface_kdl | 1 | Apache-2.0 ([ros-controls/kinematics_interface](https://github.com/ros-controls/kinematics_interface)) |
| gstreamer1.0-plugins-base | 1 | LGPL-2.1 ([GStreamer/gst-plugins-base](https://github.com/GStreamer/gst-plugins-base)) |
| gstreamer1.0 | 1 | LGPL-2.1-or-later |
| geometric_shapes | 1 | BSD-3-Clause |
| force_torque_sensor_broadcaster | 1 | Apache-2.0 ([ros-controls/ros2_controllers](https://github.com/ros-controls/ros2_controllers)) |
| fastrtps | 1 | Apache-2.0 |
| eigen3_cmake_module | 1 | Apache-2.0 |
| compressed_image_transport | 1 | BSD-3-Clause ([ros-perception/image_transport_plugins](https://github.com/ros-perception/image_transport_plugins)) |
| compressed_depth_image_transport | 1 | BSD-3-Clause ([ros-perception/image_transport_plugins](https://github.com/ros-perception/image_transport_plugins)) |
| cmake | 1 | BSD-3-Clause ([Kitware/CMake](https://github.com/Kitware/CMake)) |
| backward_ros | 1 | MIT ([pal-robotics/backward_ros](https://github.com/pal-robotics/backward_ros)) |
| admittance_controller | 1 | Apache-2.0 ([ros-controls/ros2_controllers](https://github.com/ros-controls/ros2_controllers)) |

### Python dependencies (VLA stack)

Pinned in `rpp/motion/fr3-vla/requirements-pi05.lock`.

| Package | Version | License | Source |
| --- | --- | --- | --- |
| annotated-doc | 0.0.5 | MIT ([fastapi/annotated-doc](https://github.com/fastapi/annotated-doc)) | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| annotated-types | 0.8.0 | MIT | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| anyio | 4.15.1 | MIT ([agronholm/anyio](https://github.com/agronholm/anyio)) | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| certifi | 2026.10.19 | MPL-2.0 | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| click | 8.5.0 | BSD-3-Clause ([pallets/click](https://github.com/pallets/click)) | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| docopt | 0.6.2 | MIT | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| docstring-parser | 0.18.0 | MIT | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| filelock | 4.2.4 | MIT | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| flatbuffers | 25.12.19 | Apache-2.0 | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| fsspec | 2026.9.0 | BSD-3-Clause ([fsspec/filesystem_spec](https://github.com/fsspec/filesystem_spec)) | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| h11 | 0.16.0 | MIT | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| hf-xet | 1.7.0 | Apache-2.0 | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| httpcore | 1.0.9 | BSD-3-Clause | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| httpx | 0.28.1 | BSD-3-Clause | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| huggingface-hub | 1.33.0 | Apache-2.0 | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| idna | 3.20 | BSD-3-Clause ([kjd/idna](https://github.com/kjd/idna)) | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| jinja2 | 3.1.6 | BSD-3-Clause | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| jsonargparse | 4.52.0 | MIT ([mauvilsa/jsonargparse](https://github.com/mauvilsa/jsonargparse)) | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| loguru | 0.7.3 | MIT | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| markdown-it-py | 4.2.0 | MIT | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| markupsafe | 3.0.4 | BSD-3-Clause ([pallets/markupsafe](https://github.com/pallets/markupsafe)) | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| mdurl | 0.1.2 | MIT | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| mpmath | 1.3.0 | BSD-3-Clause | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| networkx | 3.7 | BSD-3-Clause ([networkx/networkx](https://github.com/networkx/networkx)) | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| num2words | 0.5.14 | LGPL-2.1-only ([savoirfairelinux/num2words](https://github.com/savoirfairelinux/num2words)) | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| numpy | 2.2.6 | BSD-3-Clause | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| onnxruntime | 1.31.0 | MIT | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| opencv-python-headless | 4.13.0.92 | Apache-2.0 | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| openvino | 2026.1.0 | Apache-2.0 ([openvinotoolkit/openvino](https://github.com/openvinotoolkit/openvino)) | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| openvino-telemetry | 2025.2.0 | Apache-2.0 | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| openvino-tokenizers | 2026.1.0.0 | Apache-2.0 | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| packaging | 26.3 | BSD-2-Clause ([pypa/packaging](https://github.com/pypa/packaging)) | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| physicalai | 0.1.1 | Apache-2.0 | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| protobuf | 7.36.2 | BSD-3-Clause | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| pydantic | 2.14.1 | MIT ([sponsors/samuelcolvin](https://github.com/sponsors/samuelcolvin)) | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| pydantic-core | 2.50.1 | MIT ([sponsors/samuelcolvin](https://github.com/sponsors/samuelcolvin)) | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| pygments | 2.21.0 | BSD-2-Clause ([pygments/pygments](https://github.com/pygments/pygments)) | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| pynokhwa | 0.1.2 | MIT | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| pyturbojpeg | 1.8.3 | MIT | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| pyyaml | 6.0.3 | MIT | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| regex | 2026.9.29 | Apache-2.0 ([mrabarnett/mrab-regex](https://github.com/mrabarnett/mrab-regex)) | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| rich | 15.0.0 | MIT | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| safetensors | 0.8.0 | Apache-2.0 | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| setuptools | 79.0.1 | MIT ([pypa/setuptools](https://github.com/pypa/setuptools)) | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| shellingham | 1.5.4 | ISC License | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| shtab | 1.13.0 | MPL-2.0 | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| sympy | 1.14.0 | BSD-3-Clause | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| tokenizers | 0.22.2 | Apache-2.0 | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| tqdm | 4.70.1 | MPL-2.0 AND MIT | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| transformers | 5.3.0 | Apache-2.0 | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| typer | 0.27.3 | MIT ([fastapi/typer](https://github.com/fastapi/typer)) | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| typeshed-client | 2.14.0 | MIT | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| typing-extensions | 4.16.0 | PSF-2.0 ([python/typing_extensions](https://github.com/python/typing_extensions)) | `rpp/motion/fr3-vla/requirements-pi05.lock` |
| typing-inspection | 0.4.4 | MIT ([pydantic/typing-inspection](https://github.com/pydantic/typing-inspection)) | `rpp/motion/fr3-vla/requirements-pi05.lock` |

## Environment

### Container base images

| Image | Pin | License |
| --- | --- | --- |
| `python:3.12-slim-bookworm` | digest-pinned in `deployment/images/config-tool.Dockerfile` | Mixed (per-package) |
| `ros:jazzy-ros-base-noble` | digest-pinned in the ROS image Dockerfiles | Mixed (per-package) |

### Deployment and simulation Python tooling

| Package | Version | License | Source |
| --- | --- | --- | --- |
| attrs | 26.1.0 | MIT ([sponsors/hynek](https://github.com/sponsors/hynek)) | `deployment/requirements.txt` |
| freetype-py | 2.5.1 | BSD-3-Clause | `deployment/images/simulation-requirements.txt` |
| imageio | 2.38.1 | BSD-2-Clause ([imageio/imageio](https://github.com/imageio/imageio)) | `deployment/images/simulation-requirements.txt` |
| jsonschema | 4.26.0 | MIT | `deployment/requirements.txt` |
| matplotlib | 3.11.2 | PSF-based (Matplotlib License) ([matplotlib/matplotlib](https://github.com/matplotlib/matplotlib)) | `deployment/images/simulation-requirements.txt` |
| numpy | 1.26.4 | BSD-3-Clause | `deployment/images/simulation-requirements.txt` |
| Pillow | 13.0.0 | MIT-CMU ([python-pillow/Pillow](https://github.com/python-pillow/Pillow)) | `deployment/images/simulation-requirements.txt` |
| pycollada | 0.9.3 | BSD-3-Clause | `deployment/images/simulation-requirements.txt` |
| pyglet | 2.1.19 | BSD-3-Clause ([pyglet/pyglet](https://github.com/pyglet/pyglet)) | `deployment/images/simulation-requirements.txt` |
| PyOpenGL | 3.1.10 | BSD-3-Clause | `deployment/images/simulation-requirements.txt` |
| PyYAML | 6.0.4 | MIT | `deployment/requirements.txt` |
| sapien | 3.0.3 | MIT | `deployment/images/simulation-requirements.txt` |
| scipy | 1.17.1 | BSD-3-Clause | `deployment/images/simulation-requirements.txt` |
| six | 1.17.0 | MIT | `deployment/images/simulation-requirements.txt` |
| transforms3d | 0.4.2 | BSD-3-Clause | `deployment/images/simulation-requirements.txt` |
| trimesh | 5.2.0 | MIT | `deployment/images/simulation-requirements.txt` |
| urdf_parser_py | 0.0.4 | BSD-3-Clause ([ros/urdf_parser_py](https://github.com/ros/urdf_parser_py)) | `deployment/images/simulation-requirements.txt` |
| viser | 1.1.1 | MIT | `deployment/images/simulation-requirements.txt` |

### Test and lint tooling

Declared only as test or lint dependencies of core packages. Not needed to build the stack.

| Dependency | Declarations | License |
| --- | --- | --- |
| ament_lint_auto | 21 | Apache-2.0 |
| ament_lint_common | 19 | Apache-2.0 |
| ament_cmake_pytest | 18 | Apache-2.0 |
| ament_cmake_xmllint | 9 | Apache-2.0 |
| ament_cmake_lint_cmake | 9 | Apache-2.0 |
| ament_cmake_pep257 | 8 | Apache-2.0 |
| ament_cmake_flake8 | 8 | Apache-2.0 |
| launch_testing | 7 | Apache-2.0 |
| ament_cmake_gmock | 7 | Apache-2.0 ([ament/ament_cmake](https://github.com/ament/ament_cmake)) |
| ament_cmake_copyright | 7 | Apache-2.0 ([ament/ament_lint](https://github.com/ament/ament_lint)) |
| ament_cmake_gtest | 6 | Apache-2.0 |
| ament_cmake_ros | 5 | Apache-2.0 ([ros2/ament_cmake_ros](https://github.com/ros2/ament_cmake_ros)) |
| ament_cmake_clang_format | 5 | Apache-2.0 |
| python3-pytest | 4 | MIT |
| ament_cmake_cppcheck | 4 | Apache-2.0 ([ament/ament_lint](https://github.com/ament/ament_lint)) |
| ros2_control_test_assets | 3 | Apache-2.0 ([ros-controls/ros2_control](https://github.com/ros-controls/ros2_control)) |
| ament_cmake_clang_tidy | 3 | Apache-2.0 ([ament/ament_lint](https://github.com/ament/ament_lint)) |
| sensor_msgs_py | 2 | BSD-3-Clause ([ros2/common_interfaces](https://github.com/ros2/common_interfaces)) |
| python3-requests | 2 | Apache-2.0 ([psf/requests](https://github.com/psf/requests)) |
| tf2_ros_py | 1 | BSD-3-Clause ([ros2/geometry2](https://github.com/ros2/geometry2)) |
| test_msgs | 1 | Apache-2.0 ([ros2/rcl_interfaces](https://github.com/ros2/rcl_interfaces)) |
| ros2topic | 1 | Apache-2.0 ([ros2/ros2cli](https://github.com/ros2/ros2cli)) |
| python3-tqdm | 1 | MPL-2.0 AND MIT ([tqdm/tqdm](https://github.com/tqdm/tqdm)) |
| numpy | 1 | BSD-3-Clause |
| launch_testing_ros | 1 | Apache-2.0 |
| launch_pytest | 1 | Apache-2.0 ([ros2/launch](https://github.com/ros2/launch)) |

## Licenses to accept

Rows whose license is copyleft (GPL, LGPL), mixed, or UNKNOWN - verify. The user must accept these before the environment is brought up.

| Section | Dependency | License |
| --- | --- | --- |
| Build and run core: Python | num2words | LGPL-2.1-only |
| Build and run core: ROS and system | gstreamer1.0 | LGPL-2.1-or-later |
| Build and run core: ROS and system | gstreamer1.0-plugins-base | LGPL-2.1 |
| Build and run core: ROS and system | libcap-dev | UNKNOWN - verify |
| Build and run core: ROS and system | libqt5-core | LGPL-3.0-only |
| Build and run core: ROS and system | libqt5-gui | LGPL-3.0-only |
| Build and run core: ROS and system | libqt5-widgets | LGPL-3.0-only |
| Build and run core: ROS and system | pkg-config | GPL-2.0-only |
| Build and run core: ROS and system | qtbase5-dev | LGPL-3.0-only |
| Build and run core: ROS and system | v4l-utils | GPL-2.0-only |
| Demo-only: ROS and system | olv_module_descriptions | UNKNOWN - verify |
| Environment: base images | `python:3.12-slim-bookworm` | Mixed (per-package) |
| Environment: base images | `ros:jazzy-ros-base-noble` | Mixed (per-package) |

## Demo-only third-party

Packages under `rpp/third_party/` that the core stack does not require. Install them only for the demo environment.

### Packages

| Component | Package | Version | License |
| --- | --- | --- | --- |
| [rpp/third_party/franka-ros2/franka_bringup](rpp/third_party/franka-ros2/franka_bringup/) | franka_bringup | 3.5.2 | Apache-2.0 |
| [rpp/third_party/franka-ros2/franka_description_extensions/franka_mobile_sensors](rpp/third_party/franka-ros2/franka_description_extensions/franka_mobile_sensors/) | franka_mobile_sensors | 3.5.2 | Apache-2.0 |
| [rpp/third_party/franka-ros2/franka_description_extensions/franka_vision_and_manipulation_kit](rpp/third_party/franka-ros2/franka_description_extensions/franka_vision_and_manipulation_kit/) | franka_vision_and_manipulation_kit | 3.5.2 | Apache-2.0 |
| [rpp/third_party/franka-ros2/franka_desk_api](rpp/third_party/franka-ros2/franka_desk_api/) | franka_desk_api | 3.5.2 | Apache-2.0 |
| [rpp/third_party/franka-ros2/franka_example_controllers](rpp/third_party/franka-ros2/franka_example_controllers/) | franka_example_controllers | 3.5.2 | Apache-2.0 |
| [rpp/third_party/franka-ros2/franka_fr3_moveit_config](rpp/third_party/franka-ros2/franka_fr3_moveit_config/) | franka_fr3_moveit_config | 3.5.2 | Apache-2.0 |
| [rpp/third_party/franka-ros2/franka_gazebo/franka_gazebo_bringup](rpp/third_party/franka-ros2/franka_gazebo/franka_gazebo_bringup/) | franka_gazebo_bringup | 3.5.2 | Apache-2.0 |
| [rpp/third_party/franka-ros2/franka_gazebo/franka_gazebo_hardware](rpp/third_party/franka-ros2/franka_gazebo/franka_gazebo_hardware/) | franka_gazebo_hardware | 3.5.2 | Apache-2.0 |
| [rpp/third_party/franka-ros2/franka_gripper](rpp/third_party/franka-ros2/franka_gripper/) | franka_gripper | 3.5.2 | Apache-2.0 |
| [rpp/third_party/franka-ros2/franka_mobile](rpp/third_party/franka-ros2/franka_mobile/) | franka_mobile | 3.5.2 | Apache-2.0 |
| [rpp/third_party/franka-ros2/franka_mobile_fr3_duo_moveit_config](rpp/third_party/franka-ros2/franka_mobile_fr3_duo_moveit_config/) | franka_mobile_fr3_duo_moveit_config | 3.5.2 | Apache-2.0 |
| [rpp/third_party/franka-ros2/franka_ros2](rpp/third_party/franka-ros2/franka_ros2/) | franka_ros2 | 3.5.2 | Apache-2.0 |
| [rpp/third_party/franka-ros2/franka_selfcollision](rpp/third_party/franka-ros2/franka_selfcollision/) | franka_selfcollision | 3.5.2 | Apache-2.0 |
| [rpp/third_party/franka-ros2/franka_spine/franka_spine_examples](rpp/third_party/franka-ros2/franka_spine/franka_spine_examples/) | franka_spine_examples | 3.5.2 | Apache-2.0 |
| [rpp/third_party/franka-ros2/franka_spine/franka_spine_msgs](rpp/third_party/franka-ros2/franka_spine/franka_spine_msgs/) | franka_spine_msgs | 3.5.2 | Apache-2.0 |
| [rpp/third_party/franka-ros2/franka_spine/franka_spine_server](rpp/third_party/franka-ros2/franka_spine/franka_spine_server/) | franka_spine_server | 3.5.2 | Apache-2.0 |
| [rpp/third_party/franka-ros2/mobile_fr3_duo_trajectory_controller](rpp/third_party/franka-ros2/mobile_fr3_duo_trajectory_controller/) | mobile_fr3_duo_trajectory_controller | 3.5.2 | Apache-2.0 |

### ROS 2 and system dependencies

| Dependency | Declarations | License |
| --- | --- | --- |
| launch_testing_ament_cmake | 5 | Apache-2.0 ([ros2/launch](https://github.com/ros2/launch)) |
| pinocchio | 3 | BSD-2-Clause ([stack-of-tasks/pinocchio](https://github.com/stack-of-tasks/pinocchio)) |
| gz_ros2_control | 3 | Apache-2.0 ([ros-controls/gz_ros2_control](https://github.com/ros-controls/gz_ros2_control)) |
| teleop_twist_joy | 2 | BSD-3-Clause ([ros2/teleop_twist_joy](https://github.com/ros2/teleop_twist_joy)) |
| rviz_default_plugins | 2 | BSD-3-Clause ([ros2/rviz](https://github.com/ros2/rviz)) |
| moveit_ros_visualization | 2 | BSD-3-Clause ([ros-planning/moveit2](https://github.com/ros-planning/moveit2)) |
| joy | 2 | BSD-3-Clause ([ros-drivers/joystick_drivers](https://github.com/ros-drivers/joystick_drivers)) |
| hardware_interface_testing | 2 | Apache-2.0 ([ros-controls/ros2_control](https://github.com/ros-controls/ros2_control)) |
| zed_wrapper | 1 | Apache-2.0 ([stereolabs/zed-ros2-wrapper](https://github.com/stereolabs/zed-ros2-wrapper)) |
| zed_description | 1 | Apache-2.0 ([stereolabs/zed-ros2-description](https://github.com/stereolabs/zed-ros2-description)) |
| trajectory_msgs | 1 | Apache-2.0 ([ros2/common_interfaces](https://github.com/ros2/common_interfaces)) |
| teleop_twist_keyboard | 1 | BSD-3-Clause ([ros2/teleop_twist_keyboard](https://github.com/ros2/teleop_twist_keyboard)) |
| sick_safetyscanners2 | 1 | Apache-2.0 ([SICKAG/sick_safetyscanners2](https://github.com/SICKAG/sick_safetyscanners2)) |
| sdformat_urdf | 1 | Apache-2.0 ([ros/sdformat_urdf](https://github.com/ros/sdformat_urdf)) |
| rviz_rendering | 1 | BSD-3-Clause ([ros2/rviz](https://github.com/ros2/rviz)) |
| ros_gz | 1 | Apache-2.0 ([gazebosim/ros_gz](https://github.com/gazebosim/ros_gz)) |
| robotiq_driver | 1 | BSD-3-Clause ([PickNikRobotics/ros2_robotiq_gripper](https://github.com/PickNikRobotics/ros2_robotiq_gripper)) |
| robotiq_description | 1 | BSD-3-Clause ([PickNikRobotics/ros2_robotiq_gripper](https://github.com/PickNikRobotics/ros2_robotiq_gripper)) |
| robotiq_controllers | 1 | BSD-3-Clause ([PickNikRobotics/ros2_robotiq_gripper](https://github.com/PickNikRobotics/ros2_robotiq_gripper)) |
| olv_module_descriptions | 1 | UNKNOWN - verify |
| moveit_planners_ompl | 1 | BSD-3-Clause ([ros-planning/moveit2](https://github.com/ros-planning/moveit2)) |
| moveit_msgs | 1 | BSD-3-Clause ([ros-planning/moveit_msgs](https://github.com/ros-planning/moveit_msgs)) |
| kdl_parser | 1 | BSD-3-Clause ([ros/kdl_parser](https://github.com/ros/kdl_parser)) |
| gz_sim_vendor | 1 | Apache-2.0 ([gazebo-release/gz_sim_vendor](https://github.com/gazebo-release/gz_sim_vendor)) |
| diff_drive_controller | 1 | Apache-2.0 ([ros-controls/ros2_controllers](https://github.com/ros-controls/ros2_controllers)) |
| ament_pep257 | 1 | Apache-2.0 ([ament/ament_lint](https://github.com/ament/ament_lint)) |
| ament_flake8 | 1 | Apache-2.0 ([ament/ament_lint](https://github.com/ament/ament_lint)) |
| ament_copyright | 1 | Apache-2.0 ([ament/ament_lint](https://github.com/ament/ament_lint)) |

## License summary

| License | Count |
| --- | --- |
| Apache-2.0 | 170 |
| BSD-3-Clause | 67 |
| MIT | 38 |
| BSD-2-Clause | 5 |
| LGPL-3.0-only | 4 |
| MPL-2.0 | 3 |
| GPL-2.0-only | 2 |
| MPL-2.0 AND MIT | 2 |
| Mixed (per-package) | 2 |
| UNKNOWN - verify | 2 |
| 3-Clause BSD | 1 |
| ISC License | 1 |
| LGPL-2.1 | 1 |
| LGPL-2.1-only | 1 |
| LGPL-2.1-or-later | 1 |
| MIT-CMU | 1 |
| PSF-2.0 | 1 |
| PSF-based (Matplotlib License) | 1 |
| Qhull (custom permissive license) | 1 |
| zlib | 1 |

Unresolved entries (UNKNOWN - verify): 2; see Open items.

## Open items and drift

- `requirements-pi05.lock` pins `rich==15.0.0`, but `requirements-pi05.in` constrains `rich<15` (viser). Regenerate the lock.
- [rpp/experience/render-publisher](rpp/experience/render-publisher/) and [rpp/infra/camera-shm](rpp/infra/camera-shm/) have no component `DEPENDENCIES.md`. Those are nested repositories, so changes go upstream.
- `libcap-dev`: upstream LICENSE not found at the expected paths on the default branch. Check the libcap source tarball.
- `joint_state_publisher` and `joint_state_publisher_gui`: BSD-3-Clause is from `package.xml`. The upstream LICENSE file was not found at the expected path.
- `olv_module_descriptions` is a demo-only dependency of `franka_mobile_sensors`. No public upstream was found. Confirm the owner and license before the demo ships.
