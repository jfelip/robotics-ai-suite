<!-- Copyright (c) 2026 Intel Corporation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# policy_execution_guardrails

ROS 2 (Jazzy) C++ package implementing the `intel_peg_node` 1 kHz differential-IK safety filter
(dense QP with FCL and ESDF CBF constraints), the `VelocityShapingController` `ros2_control`
plugin, and the `collision_constraint_loader_node.py` YAML obstacle feeder. See the
[component README](../README.md) for algorithm and tuning details.

## Nodes, plugins, and libraries

| Artifact                                             | Purpose                                                                          |
| ---------------------------------------------------- | -------------------------------------------------------------------------------- |
| `intel_peg_node`                                     | 1 kHz differential-IK node enforcing joint limits, self-collision, FCL, and ESDF.|
| `policy_execution_guardrails/VelocityShapingController` | Ruckig jerk-limited `ros2_control` joint-velocity controller plugin.           |
| `collision_constraint_loader_node.py`                | Loads static YAML obstacle primitives into `~/add_collision`.                    |
| `policy_execution_guardrails::intel_peg_core`        | Exported C++ solver library (kinematics, dense QP, CBF filter, FCL/ESDF rows).   |
| `policy_execution_guardrails::intel_peg_urdf_model`  | Exported URDF collision and kinematic chain builder library.                     |
| `policy_execution_guardrails::velocity_shaper`       | Exported Ruckig velocity-shaping library.                                        |

## Main topics and services

- **Inputs:** `joint_state_topic` (`sensor_msgs/msg/JointState`), `twist_input_topic`
  (`geometry_msgs/msg/TwistStamped`), `joint_velocity_input_topic`
  (`std_msgs/msg/Float64MultiArray`), optional ESDF (`tsdf_esdf_msgs/msg/EsdfProduct`).
- **Outputs:** `joint_vel_output_topic` (`std_msgs/msg/Float64MultiArray`), diagnostics,
  constraint influence (`policy_execution_guardrails_msgs`), and debug markers.
- **Services:** `~/add_collision`, `~/remove_collision`, `~/update_collision_pose`,
  `~/enable` / ESDF toggle (`std_srvs/srv/SetBool`).

## Build and usage

```bash
colcon build --packages-up-to policy_execution_guardrails --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch policy_execution_guardrails intel_peg.launch.py \
  robot_urdf:=/path/to/robot.urdf base_frame:=base_link ee_frame:=tool0
```

`robot_urdf` and `ee_frame` are required (either as launch arguments or via `params_file:=<path>`).
