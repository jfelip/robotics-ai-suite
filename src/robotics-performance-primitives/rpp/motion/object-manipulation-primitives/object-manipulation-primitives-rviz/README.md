<!-- Copyright (C) 2026 Intel Corporation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# object_manipulation_primitives_rviz

RViz 2 (Jazzy) panel `object_manipulation_primitives_rviz/Manipulation`: a touch panel for
the `manipulation_coordinator` and `mode_orchestrator` nodes of
`object_manipulation_primitives`. Add it from the RViz Panels menu, or open
`config/manipulation_operator.rviz` of that package.

- Maintainer: Javier Felip Leon (javier.felip.leon@intel.com)
- License: Apache-2.0

## Controls

| Group | Function |
| ----- | -------- |
| Status | Coordinator `operation_state` and `status_message`, and the executor's ready signal. |
| Control mode | One button per orchestrator mode, labelled by its arm controller, IK ESDF and semantic processing: `Joint Vel / ESDF ON / Semantic processing ON` (`joint_velocity_esdf`), `Joint Vel / ESDF OFF / Semantic processing ON` (`joint_velocity`) and `Joint Imp / ESDF OFF / Semantic processing OFF` (`joint_impedance`). The status line shows the transition, the result and any failure. |
| Controller manager | Controller and hardware component states, the differential IK and velocity shaping state, semantic processing (`processing_enabled` of the orchestrator's `semantic_detector_node`) and the IK ESDF subscription. |
| End effector | Tared wrench, pose and error to the active target. |
| Object | One button per catalog object; only selectable objects are enabled. |
| Placement area | One button per placement area, in its color. |
| Velocity, Grasp candidates | `velocity_multiplier` (0 to 300 %) and `display_grasp_count`. |
| Actions | Pick, Place here, Go home, Release, Cancel, Clean up table, Recover hardware, and Run VLA. |

Pick and Place write `requested_object_id` and `requested_placement_area` to the
coordinator, then call its service. Recover hardware calls the robot's recovery service,
then activates the velocity controller, the differential IK and the velocity shaping.

Run VLA calls `/fr3_vla_pi05_leader/start_inference` (`std_srvs/Trigger`) and
displays acceptance or rejection. It stays greyed out until the orchestrator
confirms `joint_impedance` without a transition or failure, both ESDF subscription
and semantic processing are reported disabled, and the required services are
available. It is also disabled during an action or another panel request.
The button does not change the VLA deployment's dry-run setting. With dry-run
disabled, the runtime opens the gripper fully, waits for the configured opening
threshold, homes, and only then engages the policy. Confirm exclusive motion
ownership and the site's safety requirements first. Acceptance is not confirmation
that model inference has started; the VLA status line shows progress and errors.
While VLA is active, other motion actions and mode changes are disabled.
Cancel calls VLA `stop_inference` during startup, homing or inference, and also
cancels a coordinator operation if one is active. Stop acceptance is not stop
completion: controls remain locked until VLA status confirms idle. Cancel does
not request homing or jaw opening.

## Configuration

The panel stores these entries in the RViz configuration:

| Entry | Description |
| ----- | ----------- |
| `Objects` | Optional comma-separated object IDs: the object buttons and their order. All catalog objects when absent. |
| `SelectedObject` | Selected object. |
| `PlacementArea` | Selected placement area. |
| `VelocityPercent` | Velocity slider. |
| `GraspCandidateCount` | Grasp candidate slider (1 to 8). |
| `EsdfNode` | Optional IK/ESDF parameter node (default `/panda_umi_arm_peg`). |
| `RecoveryService` | Optional hardware recovery Trigger service (default `/panda_umi/recover_hardware`). |
| `ControllerManager` | Optional controller manager path (default `/panda_umi/controller_manager`). |
| `VelocityController` | Optional velocity controller name (default `arm_forward_velocity_controller`). |
| `VelocityShapingService` | Optional velocity shaping SetBool service (default `/panda_umi/arm_forward_velocity_controller/enable`). |
| `HardwareInterfaceName` | Optional hardware component name mapped to `HardwareInterfaceLabel` (default `panda_umi_FrankaHardwareInterface`). |
| `HardwareInterfaceLabel` | Display label for `HardwareInterfaceName` (default `FrankaHW Interface`). |

The coordinator and orchestrator nodes are `/manipulation_coordinator` and
`/mode_orchestrator`. The hardware recovery and status endpoints default to Panda UMI
and can be overridden per robot in the RViz panel configuration.

## Build

```bash
colcon build --packages-select object_manipulation_primitives_rviz
```

The package needs Qt 5 (`qtbase5-dev`) and `rviz_common`.
