# action_chunk_executor

ROS 2 (Jazzy) Python package that executes the action chunks of a policy (for example
an Action Chunking Transformer or a VLA model) as base-frame Cartesian or joint velocity
commands at 250 Hz, with gripper commands, `ros2_control` controller switching and RViz
trajectory markers.

- Maintainer: Javier Felip Leon (javier.felip.leon@intel.com)
- License: Apache-2.0

The package is split into these modules:

- `action_executor.py`: ROS-independent, thread-safe action timing and 6D rotation
  conversion.
- `controller_switcher.py`: asynchronous, read-back-verified `ros2_control` lifecycle
  management and the enable gates of the differential IK and the velocity shaping.
- `action_chunk_executor_node.py`: ROS I/O, the `prepare`/`stop` services, the `ready`
  topic and the fixed 250 Hz publication loop.
- `parameters.py`: declaration and validation of every parameter.
- `visualization.py`: RViz trajectory markers.
- `kinematics.py`: URDF chain parsing and forward kinematics, used for the markers of
  joint-velocity chunks.

## Prepared does not mean publishing

`prepare_on_start` defaults to `true` for compatibility with existing bringup.
Container deployments that must leave command controllers inactive at startup
set it to `false` in the node YAML. Startup then only probes controller state;
an explicit prepare request can establish the motion path later.

`/action_chunk_executor/prepare` activates/verifies the controller path and
permits new chunks; it does **not** start arm, twist, or gripper publication.
An executor with no trajectory remains silent even while `/ready` is true.
This matters when teleop shares `/panda_umi/arm/twist_cmd`: periodic idle zero
twists would overwrite teleop's nonzero commands at the differential IK subscriber.

Publication starts only after a valid action chunk is accepted. Preparation
while a chunk is executing preserves that trajectory and any completion hold.
The bounded stop/zero-hold sequence for a real trajectory is unchanged, and an
explicit stop still suppresses late chunks until preparation. This prevents
idle interference; it is not arbitration between two deliberately active
trajectory producers.

## Wire format

Input topic:

```text
/action_chunk
std_msgs/msg/Float64MultiArray
```

Payload:

```text
data[0]   = observation timestamp in ROS-clock seconds
data[1:]  = flattened actions
```

Each action contains exactly 10 values:

```text
[dx, dy, dz,
 rot6d_col0_x, rot6d_col0_y, rot6d_col0_z,
 rot6d_col1_x, rot6d_col1_y, rot6d_col1_z,
 gripper]
```

For `action_mode: joint_velocity`, each action contains eight values:

```text
[joint_velocity_1, ..., joint_velocity_7, gripper]
```

The first seven values are published unchanged to `joint_velocity_input_topic`.
When `robot_urdf` is set, the executor also subscribes to `joint_state_topic` and
integrates each action slot through FK. Those derived Cartesian position deltas are used
only for the RViz trajectory markers, so joint-velocity runs remain visually comparable to
Cartesian delta-pose runs. Without `robot_urdf` the joint-velocity markers are disabled.

The rotation convention is the first two **columns** of the delta rotation
matrix. Gram-Schmidt reconstructs the right-handed SO(3) matrix.

The timestamp must be captured from the same ROS clock used by this node when
the policy observation is captured, not when inference finishes. For example:

```python
observation_timestamp = node.get_clock().now().nanoseconds * 1e-9
```

A float64 timestamp at contemporary Unix-epoch magnitudes still provides much
finer resolution than the 4 ms control period. A custom stamped message can be
introduced later without changing the execution core.

## Timing semantics

Default policy action rate: **15 Hz** (`66.667 ms` per delta pose).

Command publication rate: **250 Hz** (`4 ms` timer period).

The executor never advances a discrete action pointer. With the default
`execution_timestamp_mode: observation`, every control tick computes:

```text
trajectory_position = (now - observation_timestamp) * trajectory_rate_hz
```

Therefore a trajectory arriving at position `3.75`:

- discards actions 0-2;
- executes action 3 with its full nominal twist only for the remaining 25% of
  that slot;
- proceeds to action 4 at its original time boundary.

The delta itself is never scaled because a trajectory arrived mid-slot.

For inference that takes a substantial fraction of the action horizon, use
`execution_timestamp_mode: reception`. The observation timestamp remains the
ordering timestamp, while producer-side freshness checks still apply. The
returned chunk starts at action 0 when it arrives. This preserves the full
horizon and avoids replacing a nearly exhausted chunk with a zero hold. The
active Panda UMI configuration uses this mode because its 15-action chunks are
generated close to their one-second execution duration.

## 250 Hz isolation

Incoming action chunks use their own callback group and a latest-only depth-1
subscription. The 250 Hz timer uses a separate callback group and is the only
code path that publishes nonzero `TwistStamped` commands.

All 6D-to-SO(3)-to-rotvec conversion is precomputed once when a chunk arrives.
For a 50-action chunk, the vectorized preprocessing is approximately 0.1 ms
median in the development environment used for this package; the high-rate path
then performs only time calculation, indexing, and message publication.
For joint-velocity mode, FK marker projection is performed once when a chunk
arrives; the high-rate path still performs only time calculation, indexing, and
raw joint-command publication.

A `MultiThreadedExecutor` with five worker threads (four callback groups and the TF
listener) allows action reception, controller-manager services, visualization, and the
command timer to make progress independently. Python/`rclpy` is still not a hard real-time scheduler;
the robot-side controller must remain responsible for safety-critical command
timeouts and hard deadlines.

## Controller lifecycle

For the Panda UMI deployment, this node manages activation of the preloaded
motion controller and the velocity-shaping and differential-IK gates:

```yaml
manage_controllers: true
motion_controllers:
  - arm_forward_velocity_controller
conflicting_controllers:
  - arm_joint_trajectory_controller
  - arm_forward_position_controller
velocity_shaping_enable_service: /panda_umi/arm_forward_velocity_controller/enable
diff_ik_enable_service: /panda_umi/controller_manager/arm_ik_enable
```

When preparation is requested, the node switches the configured controller and
enables velocity shaping. This is the idle baseline. When a new trajectory is
received, it enables differential IK and publishes commands only after all
three states are confirmed.

At startup, the executor activates the configured motion controller and
velocity shaping without claiming or changing differential IK. It reports
`/action_chunk_executor/ready` once those states are confirmed active. The differential
IK is claimed only when an action chunk arrives.

The aggregate `/action_chunk_executor/ready` topic reports complete motion
readiness. The provider feedback topics are the authoritative individual state
signals.

For components that can disable themselves, configure their authoritative
transient-local `std_msgs/msg/Bool` feedback topics separately:

```yaml
diff_ik_feedback_topic: /panda_umi/arm_ik_state
velocity_shaping_feedback_topic: /panda_umi/arm_forward_velocity_controller/state
```

Once either feedback topic is configured, the executor requires a received
`true` value before reporting ready and immediately reports not-ready after a
received `false`. The downstream providers must publish their actual current
state, including self-disables; the executor does not infer it from service
acknowledgements.

Controller service calls are asynchronous and run outside the 250 Hz callback.
If controller services are unavailable or activation cannot be verified, the
node fails safe and does not emit nonzero motion.

### Startup and recovery diagnostics

Controllers may finish loading at different times. Until the executor has
observed every managed motion controller active, missing/inactive controllers
are startup convergence, not runtime controller loss. An already enabled
external differential IK provider does not establish that baseline.

After a verified runtime loss, the executor checks hardware health before
reactivation. Healthy hardware skips recovery without consuming the recovery
budget. Only a dispatched hardware-recovery request consumes the one attempt
for that activation session. Controllers are allowed to reload and reconverge;
another loss after they have been verified active again blocks activation.
An auxiliary enable rejection (for example, shaping is still stopping) does
not reset the hardware-recovery budget or clear a safety block.

Inactive feedback warnings include the pending operation, controller states,
retry delay and `activation_blocked`/`block_reason`. Persistent warnings are
throttled independently per component. `request sent` denotes a real service
dispatch; `accepted` denotes a service acknowledgement, not readiness.
Enable-service requests have a bounded response deadline. If a response does
not arrive, the executor releases the pending operation, invalidates the
cached service state, waits through the normal retry backoff, and retries. A
late response from the expired request is ignored so it cannot overwrite the
new request's state.
`recovery_completed` means the hardware-recovery service reported success;
controller reconvergence and required feedback are still checked separately.
`Motion path ready` is logged only after those checks pass.

The velocity-shaper Bool reports **lifecycle active AND armed**. A timing trip
disarms shaping and requests a shaped stop; a normal command timeout requests
zero velocity but does not disarm it. The controller's non-realtime diagnostics
report `reason=timing_trip`, the actual passed update period and the configured
cutoff. `max_period_us` in timing telemetry instead measures steady-clock
spacing between update invocations; it is not the guard's input period.
Neither this recovery handling nor these diagnostics relax any safety limits.

To clear an activation block, neutralize command sources and use the executor's
`/action_chunk_executor/prepare` (`std_srvs/srv/Trigger`) service. A successful
response only accepts preparation: verify authoritative shaping feedback and
`/action_chunk_executor/ready` before resuming input. Repeated timing trips need
timing investigation, not an unconditional safety-limit increase. In the
official Panda UMI deployment, diagnostics must target ROS domain **131**, not
identically named test nodes in other domains.

When the last trajectory ends, the node:

1. publishes zero twist at 250 Hz for `zero_hold_time_s` (default 20 ms);
2. atomically clears only the trajectory generation that initiated the stop;
3. disables differential IK once, then relinquishes ownership of it so other
  consumers may enable it without being stopped by this executor.

The motion controller is released only when
`release_controllers_on_completion` is enabled. In that mode, velocity shaping
is also disabled as the controller is deactivated.

A new chunk arriving during this stop sequence supersedes it without being
cleared by the old generation.

If another component owns controller lifecycle, set:

```yaml
manage_controllers: false
```

## Optional freshness watchdog

The requested default behavior is preserved: if inference stops, the final
trajectory may execute until its own end.

For hardware deployments where executing the long-horizon tail is undesirable,
configure `input_timeout_s`. For a nominal ~4 Hz policy, a value around `0.75`
seconds is a reasonable starting point **after measuring actual worst-case
inference jitter**.

```yaml
input_timeout_s: 0.75
```

The node then starts its zero/deactivation sequence if no newer chunk arrives
within that interval.

## Optional Cartesian safety validation

Malformed network outputs are rejected before entering the control loop:

- invalid shape;
- NaN/Inf;
- degenerate or collinear 6D rotation columns;
- timestamps from an inconsistent clock domain;
- completely stale trajectories.

Optional reject-on-violation Cartesian limits are also provided:

```yaml
max_linear_speed_mps: 0.0
max_angular_speed_rad_s: 0.0
```

`0.0` disables the corresponding check. Set application-specific values before
hardware deployment when equivalent limits are not already enforced in your
lower-level controller. Inputs are rejected rather than clamped so accepted ACT
actions retain their intended geometry.

## RViz visualization

Marker topic:

```text
/action_trajectory
visualization_msgs/msg/MarkerArray
```

The predicted path is anchored using the end-effector TF at the original
observation timestamp, then base-frame translation deltas are cumulatively
integrated.

Colors:

- **gray**: part of the newly received trajectory that had already expired
  before this trajectory actually began commanding the controller;
- **green**: portion of this trajectory that has actually been commanded;
- **orange sphere**: current temporal position;
- **blue**: future portion of the active chunk.

This distinction is intentional: with inference latency, actions 0-2 of a newly
received chunk may be in the past but were not executed from that chunk.

Visualization runs on its own timer (30 Hz by default) and does not run in the
250 Hz command callback.

## Gripper output

The node publishes the raw gripper value through the configured
`gripper_command_topic`. With `gripper_command_mode: effort`, a fully open
command publishes `-1.1` and every other command publishes
`gripper_effort_n` (10 N by default) to the signed effort interface. With
`gripper_command_mode: position`, the normalized value is mapped to the
configured physical opening width.

## Parameters

The defaults are robot neutral. `config/action_chunk_executor.yaml` is the reference
configuration of the Panda UMI robot in the RPP stack, which the RPP deployment copies
into its site bundle.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `action_topic` | `/action_chunk` | Input chunks (`std_msgs/Float64MultiArray`). |
| `action_mode` | `cartesian_delta_pose` | `cartesian_delta_pose`, `task_space_twist` or `joint_velocity`. |
| `action_dimension` | `0` | Values per action; `0` selects the mode default (10 or 8). |
| `twist_topic` | `/twist_controller/reference` | `TwistStamped` output of the Cartesian modes. |
| `joint_velocity_input_topic` | `~/joint_velocity_cmd` | Joint velocity output of `joint_velocity`. |
| `base_frame`, `end_effector_frame` | empty | Twist frame and marker anchor. `base_frame` is required except in `joint_velocity` mode without markers; `end_effector_frame` is required while `visualization_rate_hz > 0`. |
| `joint_state_topic`, `robot_urdf`, `robot_model_ee_frame` | `joint_states`, empty, empty | Robot model of the joint-velocity markers. |
| `trajectory_rate_hz` | `15.0` | Policy action rate. |
| `execution_timestamp_mode` | `observation` | `observation` or `reception`, see Timing semantics. |
| `input_timeout_s`, `max_future_timestamp_s`, `zero_hold_time_s` | `0.0`, `0.05`, `0.02` | Freshness and stop timing. |
| `max_linear_speed_mps`, `max_angular_speed_rad_s` | `0.0` | Optional reject-on-violation limits; `0.0` disables them. |
| `publish_gripper_commands`, `gripper_command_topic`, `gripper_command_mode` | `true`, `~/gripper_cmd`, `effort` | Gripper output, see Gripper output. |
| `manage_controllers`, `prepare_on_start` | `true`, `true` | Controller lifecycle management and startup preparation. |
| `motion_controllers`, `conflicting_controllers`, `controller_manager_name` | `[twist_controller]`, none, `/controller_manager` | Controllers to activate and to deactivate. |
| `diff_ik_enable_service`, `velocity_shaping_enable_service`, `recovery_service` and their `*_feedback_topic` | empty | Optional enable gates and hardware recovery. |
| `prepare_service`, `stop_service`, `ready_topic` | `/action_chunk_executor/{prepare,stop,ready}` | The executor's own interfaces. |
| `marker_topic`, `visualization_rate_hz` | `/action_trajectory`, `30.0` | RViz markers. |

An invalid configuration stops the node at startup with one error line.

## Build and run

Clone the repository into the `src` folder of a ROS 2 Jazzy workspace and build:

```bash
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select action_chunk_executor
source install/setup.bash
```

Run with a parameter file:

```bash
ros2 run action_chunk_executor action_chunk_executor_node \
  --ros-args --params-file /path/to/robot_action_executor.yaml
```

or with the launch file, which loads `config/action_chunk_executor.yaml` unless
`params_file` is given:

```bash
ros2 launch action_chunk_executor action_chunk_executor.launch.py \
  params_file:=/path/to/robot_action_executor.yaml
```

The launch file also takes `use_sim_time`, `action_topic`, `action_mode`,
`action_dimension` and `publish_gripper_commands`. The node stops cleanly on Ctrl-C.

Run the package unit tests with `colcon test --packages-select action_chunk_executor` or
`pytest test/`. The release acceptance runs the same suite (`test/test_action_chunk_executor_*.py`)
inside the `orchestration` image.

## Production deployment checklist

Before enabling robot motion, verify:

1. `base_frame`, `end_effector_frame`, and `twist_topic` match the robot.
2. Producer and executor use the same ROS clock/time domain.
3. The 6D output is the first two **columns** of the base-frame delta rotation.
4. All `motion_controllers` are preloaded and configured by `ros2_control`.
5. The downstream twist controller has an independent command timeout/watchdog.
6. Robot/application Cartesian limits are enforced either here or downstream.
7. `input_timeout_s` is chosen from measured inference-latency statistics if
   long-horizon tail execution is not acceptable.
8. RViz gray/green/blue progress matches logged action indices on a dry run.
9. Run a zero-motion chunk test before sending learned actions.

## Compatibility

The controller-manager service usage follows the modern ROS 2
`activate_controllers` / `deactivate_controllers`, `activate_asap`, and duration
`timeout` API and is suitable for supported ros2_control releases such as
Humble/Jazzy and newer releases that retain this service contract.
