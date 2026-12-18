# Integration tests

The integration suite starts a simulated robot and the full RPP stack, drives scripted scenarios,
and verifies results against simulator ground truth.
It covers Policy Execution Guardrails (PEG), online calibration, ESDF mapping, semantic fusion,
scripted manipulation, and VLA manipulation.
The suite runs only in simulation.
Simulation results do not establish physical safety on a real robot.

The tests live in [tests/integration/](../../tests/integration).
The [rpp_integration_tests.py](../../scripts/rpp_integration_tests.py) runner starts a fresh stack,
runs `pytest` against it inside `rpp-dev:0.1.0`, and stops the stack afterward.
For interactive exploration without running the automated suite, see the
[simulated demo](simulated-demo.md).

## Prerequisites

Prepare the host and images before running the suite:

- **Single-host setup (`--target compose`).** Complete [simulated demo](simulated-demo.md) setup so
  `sites/sim-manipulation` is rendered and the simulation image families are built.
  Build `rpp-dev` as well (`python3 -m deployment.build.build_all`).
- **Split-host setup (`--target split`).** Follow the
  [dual-machine simulated demo](dual-machine-demo.md) to set up Machine A (simulator host),
  Machine B (demo host), and the wired CycloneDDS link.
  In addition, verify three runner requirements on Machine B:
  - Key-based SSH works from Machine A (`ssh -o BatchMode=yes <user>@<machine-b-ip> true`).
  - `~/rpp-ws/src/robotics-performance-primitives` (or `~/rpp-ws/src`) is checked out and built at
    the same commit as Machine A.
  - An exported Pi0.5 OpenVINO model is available on Machine B (passed with `--vla-model` or
    `RPP_VLA_MODEL`).
    See [VLA policies](../development/vla-policies.md#fine-tune-and-export-a-pi05-model) to
    fine-tune and export a model.
- **Optional GUI (`--viewer` or `--rviz`).** An unlocked desktop display (`DISPLAY`) is required.

## Run

Run the full split-host suite, a single test area, or the single-host Compose target:

```bash
# Simulator on Machine A, stack on Machine B, with viewer and RViz open on Machine A.
scripts/rpp_integration_tests.py --target split --peer <machine-b-ip> --interface <nic> \
  --vla-model /path/to/<vla-model-dir> --viewer --rviz

# One area only, using a pytest -k expression.
scripts/rpp_integration_tests.py --target split --peer <machine-b-ip> --interface <nic> \
  --vla-model /path/to/<vla-model-dir> -k test_30_peg

# Single-host Compose deployment of sites/sim-manipulation.
scripts/rpp_integration_tests.py --target compose
```

The `--target compose` target uses the scene and viewer settings from `site.yaml` and has no VLA
runtime container, so `test_70_vla` skips automatically.

Passing `--rviz` opens [integration.rviz](../../tests/integration/rviz/integration.rviz) with the
Panda UMI robot, active PEG constraint markers, magenta ESDF voxels, semantic object tracks,
coordinator targets, teleop command arrows, action trajectories, and all five camera feeds.
In `--transport compressed` mode, RViz subscribes to compressed RGB topics automatically.
Pass `--rviz-config <path>` to use another layout.

<details>
<summary>All runner options</summary>

| Option                                | Default                                     | Meaning                                                                                                                     |
| ------------------------------------- | ------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------- |
| `--target split\|compose`             | `split`                                     | Deployment under test                                                                                                       |
| `--transport shm\|image\|compressed`  | `compressed` (`split`), `shm` (`compose`)   | Single camera transport used across the pipeline                                                                            |
| `--depth-compression auto\|rvl\|none` | `auto` (`compressed`), `none` otherwise     | Depth compression in `compressed` mode: `auto` enables RVL only when both ends support it, else raw                         |
| `--peer`, `--ssh-user`                | `$RPP_DEMO_HOST`, `$RPP_SSH_USER` / `$USER` | Machine B address and SSH user for `--target split`                                                                         |
| `--interface`, `--domain`             | `enp45s0`, `47`                             | DDS network interface and ROS domain for `--target split`                                                                   |
| `--remote-workspace`                  | `~/rpp-ws`                                  | Workspace directory on Machine B (`src/robotics-performance-primitives/` holds RPP)                                         |
| `--site`                              | `sites/sim-manipulation`                    | Rendered site directory                                                                                                     |
| `--viewer`                            | off                                         | Open the SAPIEN physics viewer                                                                                              |
| `--rviz`                              | off                                         | Open RViz with the integration test layout                                                                                  |
| `--rviz-config`                       | `tests/integration/rviz/integration.rviz`   | Custom RViz layout file used with `--rviz`                                                                                  |
| `--scene`                             | `pick_and_sort_scene.yaml`                  | Simulation scene for the simulator and static colliders                                                                     |
| `--sim-engine mujoco\|pybullet`       | site default                                | Physics backend override for `--target split` (`compose` uses `sim-scene.launch_arguments.sim_engine` in `site.yaml`)       |
| `--vla-model`, `--vla-task`           | `$RPP_VLA_MODEL`, scenario task             | VLA model path on Machine B (required for `--target split` bring-up) and task prompt                                        |
| `--vla-attempts`                      | `3`                                         | Maximum VLA attempts                                                                                                        |
| `-k`, `-m`, `-- <args>`               | none                                        | Forwarded to `pytest`                                                                                                       |
| `--report-dir`                        | `log/integration/<timestamp>-<target>`      | Output directory for evidence JSON, JUnit XML, and session summary                                                          |
| `--ready-timeout`                     | `900.0`                                     | Seconds to wait for stack readiness during bring-up                                                                         |
| `--attach`                            | off                                         | Attach to a running stack without bring-up or teardown                                                                      |
| `--keep-up`                           | off                                         | Leave the stack running after the run finishes                                                                              |
| `--down`                              | off                                         | Tear down a stack left running by `--keep-up`                                                                               |
| `--allow-host-mismatch`               | off                                         | Allow `--target split` when Machine B runs a different Git commit                                                           |

</details>

### Standalone tests

Pass a `pytest` expression to `-k` to run one test area or a single scenario.
Use the full test file name instead of a short word such as `peg`, because a short word also
matches the offline unit tests under `tests/integration/unit`.

| `-k` selector                       | Runs                                                               |
| ----------------------------------- | ------------------------------------------------------------------ |
| `test_00_ready`                     | Stack readiness: streams, checks, and runtimes                     |
| `test_05_gripper`                   | Gripper fingers open and close to commanded widths                 |
| `test_10_semantic`                  | Fused tracks match the scene and follow a moved apple              |
| `test_20_esdf_rate`                 | ESDF and TSDF maintain their configured publish rate               |
| `test_30_peg`                       | PEG guardrail waypoints (add `and blocked` for blocked cases only) |
| `test_40_esdf_tower`                | ESDF detects a spawned block tower and PEG keeps clear of it       |
| `test_50_calibration`               | Online re-calibration of moved pole cameras                        |
| `test_60_manipulation`              | Scripted pick of an apple into the blue bin                        |
| `test_70_vla`                       | VLA places the red cube in the teal bowl                           |
| `table_reach`, `tower_blocked`, ... | Single guardrail, tower, or calibration scenario by name           |

## What the tests check

One stack serves the entire session.
Every test starts from a verified home baseline and cleans up afterward.

<details>
<summary>Session lifecycle, cleanup, and automatic restarts</summary>

Before each test, a baseline check confirms that the end effector and arm joints are at home, PEG
is active, no dynamic bodies are spawned, and all cameras are calibrated.
After each test, cleanup stops every motion source, removes spawned bodies, restores object and
camera poses, and returns the arm home.
Because teleop brings the end effector home while leaving the arm null space wherever motion
carried it, cleanup rechecks the joints after teleop and resets them in the simulator
(`/physics_sim/set_body_joints`) if they remain offset or if teleop fails.
Cleanup then waits for calibration to settle.

If cleanup leaves the session dirty, the runner stops the run, restarts both the simulator and the
demo host, and continues with the remaining tests.
Restarts are capped at 10 per run.
Under `--attach`, the runner does not own the stack and stops instead of restarting.

Teleop requires PEG to be enabled, and mode switches leave PEG disabled.
The test client enables `/panda_umi/controller_manager/arm_ik_enable` at baseline and after every
mode switch, matching the RViz panel.

</details>

| Test                   | Scenario                                                        | Pass criteria                                                                                                                                                                                                       |
| ---------------------- | --------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `test_00_ready`        | Stack after bring-up                                            | Nodes up, camera rates met, calibration accepted, ESDF and tracks live, coordinator ready, VLA idle; simulator real-time factor averaged over 10 s warns below 0.8 (never fails)                                    |
| `test_05_gripper`      | Gripper commanded closed (`2 cm`) and open (`8 cm`)             | Finger joints track both commanded widths within tolerance                                                                                                                                                          |
| `test_10_semantic`     | Scene objects, then `apple_2` moved                             | One track per apple, banana, and cup within 5 cm horizontally, fused from at least 2 cameras across all four pole cameras, stable, and tracking the moved apple; bowl is reported only                              |
| `test_20_esdf_rate`    | 20 s of field streams                                           | `/field/esdf` and `/field/tsdf` run at 80% of 15 Hz (or of the slowest pole camera if slower), and PEG consumes the products                                                                                        |
| `test_30_peg`          | Teleop waypoints at the base, table, poles, and workspace edge  | See [guardrail scenarios](#guardrail-scenarios)                                                                                                                                                                     |
| `test_40_esdf_tower`   | Block tower spawned at runtime, then waypoints around it        | Seen in ESDF within 3 s, no contact, blocks move under 5 mm, clearance kept, ESDF clears after removal; robot self-filtering matches each depth cohort's capture timestamp from a 60 Hz buffered mask history       |
| `test_50_calibration`  | One, then two pole cameras moved 15 mm and 1 degree             | Re-calibrated within 60 s to within 10 mm (warn up to 20 mm) and 0.5 degrees of the moved pose; unmoved cameras stay unchanged                                                                                      |
| `test_60_manipulation` | Coordinator picks an apple and places it in the blue area       | Apple rests inside the blue area, no robot contact with table, poles, or self, no PEG safety recovery; executor ramp-down at the end of each operation is reported                                                  |
| `test_70_vla`          | Red cube spawned; VLA prompted to place it in the teal bowl     | At least one of `N` attempts leaves the cube resting in the bowl; success rate is recorded                                                                                                                          |

The recordings below show cropped RViz 3D viewports from camera angles chosen for
each test.

### Readiness and ESDF field rate (`test_00_ready`, `test_20_esdf_rate`)

These two tests check telemetry without moving the arm. `test_00_ready` confirms
that every node, camera stream, TF calibration, ESDF and TSDF topic, semantic
track, coordinator service, and VLA status endpoint is live. `test_20_esdf_rate`
samples `/field/esdf` and `/field/tsdf` over 20 s to check voxel field throughput.

### Gripper actuation (`test_05_gripper`)

Commands the continuous gripper node (`/panda_umi/franka_gripper/command/position`)
to close to `0.02 m` and open to `0.08 m`, checking that the simulated finger
joints track both targets before any manipulation test runs.

```bash
scripts/rpp_integration_tests.py --target compose --rviz -k test_05_gripper
```

![RViz close-up of the gripper closing and opening during test_05_gripper](images/rpp-test-gripper.gif)

### Multi-view semantic fusion (`test_10_semantic`)

Checks that all four pole cameras produce stable 3D oriented bounding boxes and
labels for `apple`, `banana`, and `cup`, then teleports `apple_2` across the table
and confirms the fused track follows it within `5 cm`.
The low-poly teal bowl is detected by only one camera, so it does not fuse into a
multi-view track.

```bash
scripts/rpp_integration_tests.py --target compose --rviz -k test_10_semantic
```

![RViz elevated table view of semantic fusion following a moved apple during test_10_semantic](images/rpp-test-semantic.gif)

Per-camera RGB streams (`/<cam>/color/image_raw`) paired with semantic segmentation
debug masks (`/<cam>/semantic_mask/image`) across all four pole cameras as
`apple_2` moves across the table and returns:

![Four-camera RGB and semantic segmentation mask debug streams during test_10_semantic](images/rpp-test-semantic-cameras.gif)

### Guardrail scenarios

The PEG and tower tests drive the arm like a teleop operator.
A driver reads the end-effector pose from TF and streams proportional twists on
`/panda_umi/arm/twist_cmd` at 100 Hz while PEG enforces its constraints.

<details>
<summary>Waypoint rules and pass/warn thresholds</summary>

- **Reach waypoints.** The path enters a constraint's influence band while staying outside its
  minimum distance.
  The arm must arrive within 1 cm and 3 degrees inside the time budget with the expected constraint
  active.
- **Blocked waypoints.** The target lies inside the table, robot, pole, or tower, or outside the
  workspace.
  PEG must engage; reaching is not checked.
  Every blocked waypoint is followed by a reachable waypoint back inside the workspace so PEG
  recovers target tracking, and every scenario ends at home.
- **Continuous commands.** Twists stream continuously between waypoints because a gap longer than
  PEG's 0.5 s command timeout triggers recovery.
  Only the end of a scenario sends zero twists.
- **Per-constraint clearance.** PEG reports closest distances for static collision
  (`min_env_distance`), self-collision (`min_self_distance`), and ESDF (`min_esdf_distance`) on
  `/runtime_diagnostics`.
  Each reported type is checked against its own minimum minus `min_distance_margin_m`.

Every waypoint checks five conditions:

- Zero contact between the robot and itself, the table, the poles, or the tower (excluding
  structural pole-to-table contacts in simulator contacts).
- Smooth motion: joint acceleration stays within velocity-shaper limits plus 60% (to allow
  simulated joint overshoot), jerk stays bounded, and end-effector speed stays within twice the
  teleop cap over 50 ms of TF stamps.
  The largest step between PEG outputs is reported rather than failed because the downstream
  velocity controller shapes it.
- Settled hold on blocked waypoints: output joint-velocity standard deviation stays under
  0.02 rad/s with no chatter.
  Chatter and output rates under 950 Hz during a blocked hold are recorded as warnings.
- PEG `solve_ms` (mean and p99 per window): pass at or below 1.0 ms, warn up to 3.0 ms, fail above
  3.0 ms.
- PEG output rate on reach waypoints: pass at or above 950 Hz, warn down to 600 Hz, fail below
  600 Hz.
  PEG must remain active throughout.

Each threshold warning is emitted as a `pytest` warning and listed under `RPP threshold warnings`
at the end of the run with its measured value, limits, and reason.

Expected constraints are checked in PEG's influence rows for static collision, self-collision, and
ESDF constraints.
Joint limits and workspace bounds govern the stretch scenarios, where engagement is noted rather
than asserted because PEG does not emit influence rows for them.
The table scenarios park the fruit on the floor first because `joint_velocity` mode runs without
ESDF.

</details>

#### Static geometry and self-collision (`test_30_peg`)

Drives the arm with teleop velocity commands toward prohibited boundaries to verify
that PEG engages the expected constraint, keeps zero physical contact, maintains
smooth joint speeds, and recovers cleanly back to home. In the recordings, the
teleop arrow pushes into the forbidden region while green PEG constraint markers
arrest motion:

```bash
# Run all 7 PEG scenarios, or select an individual scenario with -k:
scripts/rpp_integration_tests.py --target compose --rviz -k test_30_peg
scripts/rpp_integration_tests.py --target compose --rviz -k "test_30_peg and table_blocked"
```

- Table boundary (`table_blocked`): commands the end effector `5 cm` below the
  tabletop; PEG halts the fingers above the table surface.

  ![RViz low side view of PEG stopping the gripper above the table during table_blocked](images/rpp-test-peg-table.gif)

- Camera-pole boundary (`pole_blocked`): drives the arm toward the rear-right pole
  camera PEG engages the pole constraint and stops the arm short of the pole.

  ![RViz view without TF showing the robot, camera poles with D455 geometry, and PEG constraints stopping the arm short of the back_yn pole during pole_blocked](images/rpp-test-peg-pole.gif)

- Self-collision keep-out zone (`self_blocked`): drives the gripper into the
  robot's own base column; PEG activates self-collision barriers and holds the
  wrist at the safety margin.

  ![RViz close 3/4 view of PEG arresting self-collision near the robot base during self_blocked](images/rpp-test-peg-self.gif)

#### Dynamic ESDF obstacle avoidance (`test_40_esdf_tower`)

Spawns a four-block tower (`24 cm` tall) at runtime. Because static colliders
cover only the scene's static bodies, PEG perceives the tower solely through the
magenta ESDF voxel field from `tsdf_easd_mc_cpu`. Under `joint_velocity_esdf` mode,
the test confirms that the blocks do not drift or tip and that PEG protects the
full arm geometry:

```bash
scripts/rpp_integration_tests.py --target compose --rviz -k test_40_esdf_tower
```

- Stopping short of the dynamic tower (`tower_blocked`): teleop commands push
  horizontally through the magenta ESDF voxels; yellow and green PEG ESDF
  constraint points activate on the tower face and arrest the gripper before
  contact.

  ![RViz view of PEG stopping the gripper short of a runtime-spawned ESDF block tower](images/rpp-test-esdf-tower-blocked.gif)

- Protecting the pitched wrist-camera bracket (`tower_holder_lead`): pitches the
  wrist 90 degrees so the camera leads toward the blocks, confirming that
  whole-body ESDF collision checking stops before contact for end effector additions.

  ![RViz side profile of PEG protecting the pitched D405 camera bracket from the ESDF tower](images/rpp-test-esdf-tower-holder.gif)

### Online camera calibration (`test_50_calibration`)

The pole cameras are separate simulator bodies. The test moves them with
`/physics_sim/set_body_pose` (`back_yp_link` in `one_camera`, or two cameras
together in `two_cameras`) to simulate a physical bump. Because the stack consumes
pole camera transforms solely through `/tf_static` from
`online_camera_calibration`, re-calibration is verified both in TF and in the fused
semantic object positions without disturbing unmoved cameras.

```bash
scripts/rpp_integration_tests.py --target compose --rviz -k test_50_calibration
```

### Scripted manipulation (`test_60_manipulation`)

Exercises the full perception-to-action loop through `object_manipulation_primitives`.
The coordinator reads fused semantic tracks, plans a pick-and-place trajectory with
`action_chunk_executor` and PEG, grasps an apple from the table, and places it in the blue bin.

```bash
scripts/rpp_integration_tests.py --target compose --rviz -k test_60_manipulation
```

![Front-left pole camera (front_yp) view of the manipulation coordinator picking an apple and placing it in the blue bin](images/rpp-test-manipulation-front-yp.gif)

### VLA manipulation (`test_70_vla`)

`test_70_vla` validates closed-loop vision-language-action (VLA) control.
It spawns a red cube on the table, switches the robot into `vla_demo` (`joint_impedance`) mode,
and invokes `fr3_vla` (`pi05_leader_runtime`) to grasp the red cube and place it in the teal bowl.

![Front-left pole camera (front_yp) view of a fine-tuned Pi0.5 VLA policy picking up the red cube and placing it in the teal bowl](images/rpp-test-vla-front-yp.gif)

This repository does not ship fine-tuned Pi0.5 model weights.
To fine-tune a policy with `physicalai`, export it to OpenVINO IR, and set up `~/pi05-venv` on
Machine B, follow [VLA policies](../development/vla-policies.md#fine-tune-and-export-a-pi05-model).

Run `test_70_vla` against a [dual-machine simulated demo](dual-machine-demo.md) setup:

```bash
scripts/rpp_integration_tests.py --target split --peer <machine-b-ip> --interface <nic> \
  --rviz \
  --vla-model /path/to/<vla-model-dir> \
  --vla-task "pick up the red cube and place in teal bowl" \
  -k test_70_vla
```

NOTE: `--target compose` skips `test_70_vla` automatically because the physics simulation and 
render compute and memory bandwidth requirements impact VLA inference latency
causing performance degradation.

## Camera transport

The runner selects one active camera transport for the whole pipeline (`--transport shm`,
`image`, or `compressed`), defaulting to `shm` for `--target compose` and `compressed` for
`--target split`.
In `compressed` mode, `--depth-compression auto` probes both ends for RVL depth support and enables
lossless RVL when available.
For transport architecture, topic names, measured bandwidth, and codec CPU figures, see
[image transport](../development/image-transport.md).

## Reports

Each run writes three artifacts to `--report-dir`:

- `junit.xml`: `pytest` results.
- `session.json`: target, nodes, calibration state, VLA state, and home pose.
- `evidence/<test>.json`: every check with its measured value, limit, verdict, and
  notes such as waypoint targets and VLA attempts.

## Tune limits and scenarios

- [thresholds.yaml](../../tests/integration/config/thresholds.yaml) holds every
  pass and fail limit and the teleop gains.
- [scenarios.yaml](../../tests/integration/config/scenarios.yaml) holds the
  topics, scenario waypoints, tower geometry, camera moves, and VLA cube pose.

Read the evidence of a run before changing a limit, and record the reason for each
change.

## Offline checks

The test client and configuration checks have offline unit tests that require no
ROS runtime:

```bash
python3 -m pytest tests/integration/unit
```

When ROS 2 is sourced, running `python3 -m pytest tests/integration` without
`--live` collects the live tests as skipped and runs only the unit tests.
