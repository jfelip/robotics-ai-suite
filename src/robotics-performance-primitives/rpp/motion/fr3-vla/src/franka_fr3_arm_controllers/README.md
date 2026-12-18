<!-- Copyright (c) 2026 Intel Corporation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# franka_fr3_arm_controllers

ROS 2 (Jazzy) C++ `ros2_control` plugin package exporting
`franka_fr3_arm_controllers/JointImpedanceController` for the Franka FR3 arm, along with the
one-shot `joint_impedance_spawn.launch.py` spawner.

## Plugin and launch

| Artifact                                              | Purpose                                                                           |
| ----------------------------------------------------- | --------------------------------------------------------------------------------- |
| `franka_fr3_arm_controllers/JointImpedanceController` | Real-time joint-space impedance controller plugin for `controller_manager`.       |
| `launch/joint_impedance_spawn.launch.py`              | Spawns `joint_impedance_controller` inactive on the configured controller manager.|

## Inputs, outputs, and parameters

- **Command / state interfaces:** claims FR3 effort command interfaces and reads joint position
  and velocity state interfaces via `ros2_control` (`hardware_interface`).
- **Parameters:** `arm_id`, `k_gains`, `d_gains`, joint names, and reference target topic
  configured in the controller manager YAML (for example `panda_umi_description/config/fr3_controllers.yaml`
  and [launch/joint_impedance_spawn.launch.py](launch/joint_impedance_spawn.launch.py)).

## Build and usage

```bash
colcon build --packages-select franka_fr3_arm_controllers --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch franka_fr3_arm_controllers joint_impedance_spawn.launch.py
```
