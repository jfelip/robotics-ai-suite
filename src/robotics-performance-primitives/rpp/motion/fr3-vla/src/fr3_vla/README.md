<!-- Copyright (c) 2026 Intel Corporation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# fr3_vla

ROS 2 (Jazzy) Python package providing the Pi0.5 Vision-Language-Action (VLA) leader runtime for
the Franka FR3 arm and UMI continuous gripper. See the [component README](../../README.md) for
full model setup and workflow instructions.

## Nodes

| Node                  | Purpose                                                                                             |
| --------------------- | --------------------------------------------------------------------------------------------------- |
| `pi05_leader_runtime` | Runs Pi0.5 OpenVINO inference on compressed RGB streams and publishes arm and gripper target loops. |

## Inputs and outputs

| Topic or service                          | Direction  | Description                                                                   |
| ----------------------------------------- | ---------- | ----------------------------------------------------------------------------- |
| `/<camera>/color/image_raw_c/compressed`  | Subscribed | Resized 320x180 PNG `sensor_msgs/msg/CompressedImage` observations.           |
| `/panda_umi/joint_states`                 | Subscribed | Current FR3 arm and finger joint positions (`sensor_msgs/msg/JointState`).    |
| `/panda_umi/franka_gripper/state`         | Subscribed | Continuous gripper width and state (`franka_continuous_gripper_msgs`).        |
| Arm velocity or joint-impedance command   | Published  | Action-chunk targets to `franka_fr3_arm_controllers` or velocity controller.  |
| Gripper target topic                      | Published  | Target gripper opening commands (`std_msgs/msg/Float64`).                     |
| Start, stop, and status services          | Server     | Explicit operator arming and status reporting (`std_srvs/srv/Trigger`).       |

## Configuration and usage

Default parameters live in [config/pi05_runtime.yaml](config/pi05_runtime.yaml),
[config/pi05_deployment.example.yaml](config/pi05_deployment.example.yaml), and
[config/chunk_viewer.yaml](config/chunk_viewer.yaml). Build inside a ROS 2 Jazzy workspace with
the Pi0.5 OpenVINO dependencies installed, copy and edit `pi05_deployment.example.yaml`, and
launch with `--deployment-config` (or pass `--model <path> --task "<prompt>"`):

```bash
colcon build --packages-select fr3_vla
source install/setup.bash
ros2 run fr3_vla pi05_leader_runtime --deployment-config /path/to/pi05_deployment.yaml
```
