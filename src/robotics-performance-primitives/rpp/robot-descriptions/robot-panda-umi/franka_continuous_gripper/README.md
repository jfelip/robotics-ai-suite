# Franka continuous gripper

This package provides a hardware-only ROS 2 adapter for the Franka Hand. It
owns the `libfranka::Gripper` connection and translates continuous-looking
position, velocity, and signed effort-intent commands into Franka `move()`,
`grasp()`, and `stop()` operations.

The Franka Hand does not expose streaming jaw velocity or motor torque
control. The velocity state is estimated from width samples, and effort means
commanded Franka grasp force rather than measured force or torque.

Simulation uses the Panda UMI ros2_control gripper path and does not launch
this node.

## ROS API

For the default Panda UMI namespace, the node is
`/panda_umi/franka_gripper`.

| Interface | Type | Semantics |
| --------- | ---- | --------- |
| `~/command/position` | `std_msgs/msg/Float64` | Total jaw width in meters |
| `~/command/velocity` | `std_msgs/msg/Float64` | Signed total-gap speed in m/s; positive opens |
| `~/command/effort` | `std_msgs/msg/Float64` | Positive grasp force in N; negative opens; zero stops |
| `~/stop` | `std_srvs/srv/Trigger` | Stop and wait for the active primitive to return |
| `~/homing` | `franka_msgs/action/Homing` | Exclusive Franka Hand homing operation |
| `~/state` | `franka_continuous_gripper_msgs/msg/GripperState` | Width, estimated velocity, commanded grasp force, and mode |
| `~/joint_states` | `sensor_msgs/msg/JointState` | Symmetric Franka finger state compatibility |

Only the latest desired command is retained. Changing mode, reversing
velocity, or making a sufficiently large speed/force change stops and joins
the previous operation before dispatching the replacement. Commands do not
accumulate in a FIFO queue.

Negative effort is an opening intent, not negative force. Any value below the
negative effort deadband moves toward the hardware-reported maximum width at
`effort_release_speed`; its magnitude is ignored and `commanded_effort` is
reported as zero.

## Examples

```bash
# Go to 45 mm total opening.
ros2 topic pub --once /panda_umi/franka_gripper/command/position \
  std_msgs/msg/Float64 '{data: 0.045}'

# Open at 30 mm/s. Refresh faster than command_timeout while motion is wanted.
ros2 topic pub --rate 20 /panda_umi/franka_gripper/command/velocity \
  std_msgs/msg/Float64 '{data: 0.03}'

# Close at 30 mm/s.
ros2 topic pub --rate 20 /panda_umi/franka_gripper/command/velocity \
  std_msgs/msg/Float64 '{data: -0.03}'

# Attempt a 25 N grasp. Refresh while the force intent should remain active.
ros2 topic pub --rate 20 /panda_umi/franka_gripper/command/effort \
  std_msgs/msg/Float64 '{data: 25.0}'

# Open through the signed effort-intent channel.
ros2 topic pub --rate 20 /panda_umi/franka_gripper/command/effort \
  std_msgs/msg/Float64 '{data: -1.1}'

ros2 service call /panda_umi/franka_gripper/stop std_srvs/srv/Trigger '{}'
```

## Parameters

| Parameter | Default | Meaning |
| --------- | ------- | ------- |
| `robot_ip` | required | Franka Controller address |
| `joint_names` | required | Two prefixed Franka finger joint names |
| `state_rate` | `100.0` | State polling and publication rate in Hz |
| `home_on_start` | `false` | Explicit maintenance authorization to home an unhomed hand during startup |
| `position_speed` | `0.05` | Speed passed to position `move()` |
| `position_tolerance` | `0.0005` | Position restart threshold in meters |
| `max_velocity` | `0.10` | Application velocity clamp in m/s |
| `velocity_deadband` | `0.001` | Velocity values interpreted as stop |
| `velocity_change_threshold` | `0.003` | Speed change required to restart |
| `effort_grasp_speed` | `0.03` | Speed passed to `grasp()` |
| `effort_release_speed` | `0.03` | Opening speed for negative effort intent |
| `effort_grasp_width` | `0.0` | Object width passed to `grasp()` |
| `effort_deadband` | `1.0` | Signed effort values interpreted as stop |
| `effort_change_threshold` | `1.0` | Force change required to restart grasp |
| `max_effort` | `40.0` | Application grasp-force clamp in N |
| `epsilon_inner` / `epsilon_outer` | `0.005` | Franka grasp tolerances in meters |
| `velocity_filter_alpha` | `0.2` | Width-velocity low-pass coefficient |
| `command_timeout` | `0.25` | Velocity/effort watchdog timeout in seconds |
| `position_watchdog_enabled` | `false` | Require position refresh when enabled |
| `velocity_watchdog_enabled` | `true` | Stop stale velocity commands |
| `effort_watchdog_enabled` | `true` | Stop stale effort commands |

Maximum jaw width is read from `franka::GripperState`, including after homing;
it is not hard-coded from URDF joint limits.

Startup no longer automatically homes an unhomed hand. With `home_on_start:
false`, an unhomed or invalid initial state fails startup with an explicit error
without moving the gripper. An operator must first authorize maintenance homing
using `home_on_start: true` in the node's YAML, then restore `false` for ordinary
startup. Invalid/non-finite readings never authorize homing. An already homed
hand is not homed again, regardless of this setting.

This setting only prevents implicit startup homing; command topics and the
explicit homing action remain motion-capable. Deployment-level command ownership
and operator authorization are still required.

## Exclusive ownership

Do not run the stock `franka_gripper` action server at the same time. Both
nodes would attempt to own the same Franka Hand. This adapter intentionally
retains only homing and stop compatibility; stock move, grasp, and
`control_msgs/GripperCommand` action servers are not exposed.