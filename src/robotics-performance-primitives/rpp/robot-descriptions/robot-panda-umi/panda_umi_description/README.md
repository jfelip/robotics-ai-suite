<!-- Copyright (c) 2026 Intel Corporation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# panda_umi_description

ROS 2 (Jazzy) robot description, URDF/Xacro assets, controller configurations, and hardware or
simulation bring-up launches for the Franka FR3 arm with the UMI gripper in the
`generic_robot_description` contract layout. See the [component README](../README.md) for the
complete reference.

## Launch files and nodes

| Launch file or executable         | Purpose                                                                           |
| --------------------------------- | --------------------------------------------------------------------------------- |
| `launch/robot_driver_real.launch.py` | Starts real or mock Franka FR3 `ros2_control`, gripper node, and recovery node. |
| `launch/sim_scene.launch.py`      | Launches the simulated workcell scene and rendered RGB-D cameras.                 |
| `launch/sim_control.launch.py`    | Starts simulated `ros2_control`, `robot_state_publisher`, and gripper bridge.     |
| `launch/cameras.launch.py`        | Launches `rpp_camera_shm` image compressors and wrist D405 TF bridge.             |
| `hardware_recovery`               | Exposes `recover_hardware` (`std_srvs/srv/Trigger`) for FR3 FCI error recovery.   |

## Key launch arguments

- `robot_ip`: Franka control unit IP address (required when `use_fake_hardware` is `false`).
- `robot_ns` / `tf_prefix`: robot ROS namespace (`panda_umi`) and TF prefix (`panda_umi_`).
- `use_fake_hardware`: set `true` to run with mock `ros2_control` hardware.
- `start_control_controllers`: set `false` to start disarmed with only `joint_state_broadcaster`.

## Build and usage

```bash
colcon build --packages-select panda_umi_description --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch panda_umi_description robot_driver_real.launch.py \
  robot_ns:=panda_umi tf_prefix:=panda_umi_ \
  robot_description_file:=$(ros2 pkg prefix panda_umi_description)/share/panda_umi_description/urdf/panda_umi.urdf.xacro \
  use_fake_hardware:=true
```
