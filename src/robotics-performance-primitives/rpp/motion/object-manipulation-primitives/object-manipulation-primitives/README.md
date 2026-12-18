<!-- Copyright (C) 2026 Intel Corporation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# object_manipulation_primitives

ROS 2 (Jazzy) Python package that picks and places catalog objects through the action-chunk
executor, and switches the arm between control modes.

- Maintainer: Javier Felip Leon (javier.felip.leon@intel.com)
- License: Apache-2.0

| Module | Content |
| ------ | ------- |
| `catalog/` | Object, grasp and end-effector models, strict YAML loading and grasp queries. |
| `execution/` | Tick-driven `PickPrimitive` and `PlacePrimitive`, their controller ports, and `ActionChunkMotionController`, which drives the arm and the gripper by publishing action chunks. |
| `coordinator/` | The `manipulation_coordinator` node: parameters, semantic-track intake, placement areas, grasp ranking, force feedback and RViz markers. |
| `mode_orchestrator.py`, `runtime_hooks.py`, `controller_handoff.py` | The `mode_orchestrator` node: control modes, independent hooks and verified controller switches. |
| `geometry/`, `visualization/`, `clock.py` | Pose math, marker builders and the ROS-clock time source. |

The code defaults are robot neutral. `config/` holds the Panda UMI reference
configuration: `manipulation_coordinator.yaml`, `mode_orchestrator.yaml`, the object
catalog (`objects/`, `end_effectors/`), `placement_areas.yaml` and the operator RViz layout
`manipulation_operator.rviz`.

## manipulation_coordinator

The node runs one operation at a time and reports it in the `operation_state` parameter:
`IDLE`, `PICKING`, `HELD`, `PLACING`, `HOMING` or `RELEASING`. `status_message` describes
the current step and its elapsed time.

| Service (`std_srvs/Trigger`) | Operation |
| ---------------------------- | --------- |
| `~/pick` | From `IDLE`: pick the lowest-ID selectable track of `requested_object_id`. |
| `~/place` | From `HELD`: place the object on `requested_placement_area`, then go home. |
| `~/home` | Move to the home pose. A running pick is cancelled; a running place keeps the object held. |
| `~/release` | From `HELD`: open the gripper fully where the arm is. |
| `~/cleanup` | From `IDLE`: pick every selectable object that a placement area lists and place it there, returning home between objects. |
| `~/cancel` | Stop the running operation. A cancelled place keeps the object held. |

**Perception.** The node subscribes to the confirmed tracks of the multiview semantic
tracker (`semantic_vision_msgs/MultiviewObjectTrackArray`), transforms them to
`base_frame` and maps their names (`cup`, `cup_2` or `cup__track_7`) to catalog objects.
A track is *selectable* when it was received within `detection_timeout_sec`, lies outside
every placement area and has a reachable pick grasp. `available_object_ids` lists the
selectable objects (the whole catalog while nothing is detected).

**Grasp selection.** A grasp is reachable when its horizontal distance from the base
origin is within `robot_reach_xy_m`. The reachable grasps are ranked by
`display_grasp_translation_weight` × distance + `display_grasp_rotation_weight` × angle
to the current gripper pose. The pick tries the best one first and falls back to the
catalog order. The markers show the best `display_grasp_count` grasps of the selected object.

**Pick.** Open to the grasp's opening width, move to the pregrasp, approach, close, hold
for `grasp_settle_time_sec` (longer for wide openings, up to 2 s), then lift by
`lift_distance_m` along the retreat direction.

**Place.** Move to a via point above the target, then to the pre-placement pose
(`pre_placement_height_m` above the area), approach at `placement_approach_speed_scale`,
open, wait `placement_release_dwell_time_sec` and retreat. The placed object takes the
area orientation closest to the home orientation (clean-up: to the gripper orientation). With `force_torque_enabled`, the wrench
is tared when the place starts, low-pass filtered at 100 Hz on its own thread, and a tared
force of `placement_force_threshold_n` stops the approach and releases the object.

**IK ESDF.** With `ik_esdf_enable_service` set, the node switches the IK's ESDF constraint
off when an operation starts and on again when it returns to `IDLE`, so the object being
grasped, carried or released is not an obstacle.

All timeouts and settle times use the node's ROS clock; with `use_sim_time` they follow
`/clock`. The hardware adapters are created in a background thread after startup; a missing
robot parameter is reported in `status_message` and the operation services stay unavailable.

### Topics

| Topic | Type | Direction |
| ----- | ---- | --------- |
| `semantic_tracks_topic` | `semantic_vision_msgs/MultiviewObjectTrackArray` | Subscribed |
| `action_chunk_topic` | `std_msgs/Float64MultiArray` | Published: action chunks |
| `action_chunk_ready_topic` | `std_msgs/Bool` (transient local) | Subscribed: executor ready |
| `gripper_state_topic` | `franka_continuous_gripper_msgs/GripperState` | Subscribed: gripper motion, optional |
| `diff_ik_state_topic`, `velocity_shaping_state_topic` | `std_msgs/Bool` (transient local) | Subscribed, optional; mirrored in `diff_ik_active` and `velocity_shaping_active` |
| `external_wrench_topic` | `geometry_msgs/WrenchStamped` | Subscribed with `force_torque_enabled` |
| `zeroed_wrench_topic` | `geometry_msgs/WrenchStamped` | Published: tared, filtered wrench |
| `perceived_markers_topic` | `visualization_msgs/MarkerArray` (transient local) | Published: areas, objects, grasps |
| `end_effector_pose_topic` | `geometry_msgs/PoseStamped` | Published at `tick_rate_hz` |
| `motion_error_topic` | `geometry_msgs/TwistStamped` | Published: error to the active target |
| `primitive_state_topic` | `std_msgs/String` (transient local) | Published: lower-case operation state |

The node calls `action_chunk_prepare_service` (`std_srvs/Trigger`) when the executor is
not ready, and `ik_esdf_enable_service` (`std_srvs/SetBool`). It reads the end-effector
pose from TF on a dedicated thread.

### Parameters

The static parameters are read once at startup. Empty optional topics and services
disable the input or output.

| Parameter | Default | Description |
| --------- | ------- | ----------- |
| `catalog_path` | `''` | Directory with `objects/` and `end_effectors/`; the installed `config/` when empty. |
| `placement_areas_config` | `''` | Placement area file; the installed `config/placement_areas.yaml` when empty. |
| `end_effector_profile` | `''` | **Required.** End-effector profile of the grasps. |
| `base_frame` | `''` | **Required.** Frame of the detections, the targets and the markers. |
| `end_effector_frame` | `''` | **Required.** TF frame of the grasp control point. |
| `home_pose_position`, `home_pose_orientation` | unset | **Required.** Home pose of `end_effector_frame` in `base_frame` (m, `xyzw`). The orientation is also the transport orientation of a place. |
| `semantic_tracks_topic` | `/multiview_semantic_surflet_fusion/tracks` | Tracker output. |
| `action_chunk_topic`, `action_chunk_ready_topic`, `action_chunk_prepare_service` | `/action_chunk`, `/action_chunk_executor/ready`, `/action_chunk_executor/prepare` | Executor interface. |
| `gripper_state_topic`, `diff_ik_state_topic`, `velocity_shaping_state_topic`, `ik_esdf_enable_service`, `external_wrench_topic` | `''` | Robot interfaces described above. |
| `primitive_state_topic`, `perceived_markers_topic`, `end_effector_pose_topic`, `motion_error_topic`, `zeroed_wrench_topic` | `~/primitive_state`, `~/perceived_objects/markers`, `~/end_effector_pose`, `~/motion_error`, `~/zeroed_wrench` | Outputs. |
| `tick_rate_hz` | `15.0` | Rate of the operation state machine. |
| `timeout_sec` | `20.0` | Timeout of each arm motion and gripper command. |
| `detection_timeout_sec` | `8.0` | Maximum age of a selectable track. |
| `grasp_settle_time_sec` | `1.0` | Minimum hold after closing, before the lift. |
| `display_grasp_translation_weight`, `display_grasp_rotation_weight` | `1.0`, `0.25` | Grasp ranking weights (per m, per rad). |
| `action_chunk_length`, `action_chunk_rate_hz` | `15`, `15.0` | Actions per chunk and their rate. |
| `action_chunk_motion_profile` | `s_profile` | `s_profile`: quintic position horizon; `pd`: jerk-limited PID velocity. |
| `action_chunk_max_linear_speed_mps`, `action_chunk_max_angular_speed_rps` | `0.3`, `0.5` | Speed limits, scaled by `velocity_multiplier`. |
| `action_chunk_gripper_settle_time_sec` | `0.5` | Maximum wait for the gripper to stop moving. |
| `action_chunk_gripper_quantization_m` | `0.01` | Gripper width step. |
| `action_chunk_stop_ramp_time_sec` | `0.1` | Velocity ramp-down at a reached target. |
| `action_chunk_max_tf_age_sec` | `0.1` | Older end-effector transforms are ignored. |
| `action_chunk_pd_*` | see `config/` | Gains, derivative filter and integral limits of the `pd` profile. |
| `arm_*`, `pick_*`, `lift_*`, `place_*`, `placement_transport_*` tolerances | see `config/` | Position, XY position and rotation tolerances of each motion phase (m, rad). |
| `lift_distance_m` | `0.2` | Lift after the grasp. |
| `force_torque_enabled` | `false` | Contact-aware placement. |
| `force_torque_startup_tare_samples` | `5` | Wrench samples averaged for the initial tare. |
| `force_feedback_timeout_sec`, `force_filter_time_constant_sec` | `0.2`, `0.03` | Wrench freshness and filter time constant. |
| `placement_force_threshold_n` | `9.0` | Tared contact force that releases the object. |
| `placement_approach_speed_scale` | `0.2` | Speed scale of the final place approach, in (0, 1]. |
| `placement_release_dwell_time_sec` | `0.5` | Wait after opening, before the retreat. |

Request parameters, which the operator panel writes while the node runs:

| Parameter | Default | Description |
| --------- | ------- | ----------- |
| `requested_object_id` | `''` | Object (catalog ID, alias or track key) of the next pick. |
| `requested_placement_area` | first area | Area of the next place. |
| `velocity_multiplier` | `1.0` | Live speed scale, in [0, 3]. |
| `display_grasp_count` | `3` | Grasps drawn for the selected object. |
| `robot_reach_xy_m` | `0.75` | Horizontal reach of the arm. |

Status parameters, which the node writes: `operation_state`, `status_message`,
`selected_grasp_id`, `catalog_object_ids`, `available_object_ids`, `placement_area_names`,
`placement_area_colors` (RGBA per area), `diff_ik_active` and `velocity_shaping_active`.

## mode_orchestrator

Each control mode configures the arm controller, the IK ESDF constraint and semantic
processing. `~/<mode>` (`std_srvs/Trigger`) only accepts the transition; completion is
reported on the transient-local `~/status` (JSON) and `~/active_mode` topics and by
`~/get_status`. Check that `transitioning` is false, `mode` is the requested mode and
`failures` is empty.

| Mode | Arm controller | IK ESDF | Semantic processing | Action-chunk executor |
| ---- | -------------- | ------- | ------------------- | --------------------- |
| `joint_velocity_esdf` | joint velocity | on | on | prepared |
| `joint_velocity` | joint velocity | off | on | prepared |
| `joint_impedance` | joint impedance | off | off | stopped |

A transition:

1. cancels the coordinator's operation (`cancel_service`, skipped when absent),
2. stops the executor and waits for fresh feedback (`executor_ready_topic`,
   `velocity_shaping_state_topic` and `diff_ik_state_topic` false),
3. sets the IK ESDF constraint (`esdf_service`) and semantic processing (the detector's
   `processing_enabled`, written and read back),
4. switches the arm controller with one strict `switch_controller` request (loading and
   configuring it first if needed) and verifies the result. The gripper and broadcasters
   are untouched. The impedance controller holds the current pose when it activates.
5. In the velocity modes, prepares the executor and waits for it to report ready and the
   velocity shaping active. `joint_velocity_esdf` skips this when the ESDF request failed.

Step 3 runs even when a stop failed, but the controller switch and the executor
preparation do not. Any failure ends the transition in the `fault` mode with the errors
in `failures`. A timed-out request may still complete in its backend: check the backend
before retrying.

The independent hooks `~/esdf/set_enabled`, `~/executor/set_enabled` and
`~/semantic/set_enabled` (`std_srvs/SetBool`) control one component each. An enable first
selects the joint velocity controller. Requests to one component are serialized, and
activations and executor requests share one controller-handoff lock; a conflicting
request is rejected. Hooks are rejected during a mode transition, and a mode request is
rejected while a hook runs. `~/status` reports each component's last request as
`unknown` (none yet), `pending`, `accepted`, `confirmed`, `failed` or `indeterminate` (timed out).

Duplicate semantic detectors with the same node name make the parameter write ambiguous;
the orchestrator rejects them before the write and around the read-back.

| Parameter | Default | Description |
| --------- | ------- | ----------- |
| `controller_manager` | `/controller_manager` | Controller manager node. |
| `velocity_controller`, `impedance_controller` | `joint_velocity_controller`, `joint_impedance_controller` | The arm controller pair. |
| `esdf_service` | `''` | IK ESDF constraint switch (`std_srvs/SetBool`). |
| `executor_prepare_service`, `executor_stop_service` | `/action_chunk_executor/prepare`, `/action_chunk_executor/stop` | Executor services (`std_srvs/Trigger`). |
| `executor_ready_topic`, `diff_ik_state_topic`, `velocity_shaping_state_topic` | `/action_chunk_executor/ready`, `''`, `''` | Executor feedback (`std_msgs/Bool`); an empty topic is not checked. |
| `semantic_detector_node` | `/semantic_vision_infer` | Node whose `processing_enabled` parameter is set. |
| `cancel_service` | `/manipulation_coordinator/cancel` | Coordinator cancel (`std_srvs/Trigger`). |
| `controller_timeout_s`, `controller_switch_timeout_s` | `5.0`, `2.0` | Controller-manager call and switch timeouts. |
| `service_timeout_s`, `executor_timeout_s` | `3.0`, `10.0` | Backend call timeout and executor feedback timeout. |

Starting the orchestrator calls no backend and switches no controller.

## Catalog

Object files in `objects/` (one object each, SI units, `xyzw` quaternions):

```yaml
schema_version: 1
object_id: cup
aliases: [mug]                        # optional
bounding_box:
  center: {position_m: [0, 0, 0.05], orientation_xyzw: [0, 0, 0, 1]}
  size_m: [0.08, 0.08, 0.10]
grasps:
- grasp_id: side_01
  pose: {position_m: [...], orientation_xyzw: [...]}   # control frame in the object frame
  end_effector_profile: panda_umi
  gripper_width_m: 0.06
  gripper_open_width_m: 0.08          # optional; width + clearance_m by default
  gripper_closed_width_m: 0.0         # optional; gripper_width_m by default
  skills: [pick, place]
  priority: 0                         # lower first
  quality: 0.9                        # optional; higher first at equal priority
  approach_vector: [0, 0, -1]         # object frame, from pregrasp toward the grasp
  retreat_vector: [0, 0, -1]          # optional; approach_vector by default
  pregrasp_distance_m: 0.10
  retreat_distance_m: 0.10
  clearance_m: 0.01
```

End-effector profiles in `end_effectors/` give `profile_id`, `min_width_m`, `max_width_m`
and `default_max_effort_n`; every grasp width must lie within its profile. The grasp
markers of the `panda_umi` profile draw the UMI gripper meshes of `panda_umi_description`.

`placement_areas.yaml` lists the areas with their center `position`, allowed
`orientations_xyzw`, `placement_height_m`, `pre_placement_height_m`, `size_xy`,
`color_rgba` and the `objects` that clean-up moves there.

## Launch files

| Launch file | Arguments |
| ----------- | --------- |
| `manipulation_coordinator.launch.py` | `params_file` (default `config/manipulation_coordinator.yaml`), `use_sim_time` |
| `mode_orchestrator.launch.py` | `params_file` (default `config/mode_orchestrator.yaml`), `use_sim_time` |

## Python API

The primitives do not depend on the coordinator. `Catalog.load(path)` loads a catalog;
`PickPrimitive` and `PlacePrimitive` take any controller that implements the
`ArmMotionController` and `GripperController` ports of `execution/interfaces.py`, and are
advanced by calling `tick()` until the result is terminal.
