# Real-hardware bring-up and cutover

Use this runbook to bring up a rendered RPP site on a physical robot, verify readiness,
authorize bounded motion, recover from faults, and roll back if needed.

Previous steps:

1. Verify your workstation, kernel, robot arm, and cameras against the
   [supported reference platform](../getting-started/supported-platform.md).
2. Configure your cameras, validate the simulated site, build the six real-hardware images, and
   render your real-hardware site (`$SITE_DIR/rendered/compose.yaml`) with
   [install and configure a site](new-site.md).
3. Mount the table AprilTags with [AprilTag calibration targets](calibration-tags.md).
4. For a formal production handover, package a verified Release Bundle with
   [pre-cutover acceptance](pre-cutover.md).

## Safety boundary

Follow these rules before you run any command on a physical robot:

- **Start disarmed.** Every real-hardware bring-up starts with sensor feedback active, the arm
  controller inactive, and the gripper unhomed.
  Keep `start_control_controllers: false`, `home_on_start: false`, and `prepare_on_start: false`.
  Starting containers is not permission to home the arm or hand, recover hardware, prepare
  controllers, or enable a control mode.
- **Keep the physical emergency stop within reach.** Run in a supervised test area with an empty
  hand or a properly supported payload whenever `robot-hardware` runs.
  Never use `docker compose down` as an emergency stop.
- **Use `deployment.operate.bringup`.** Never start a physical robot with plain `docker compose up`.
  Plain Compose skips host preflight, single-project ownership checks, inactive arm controller
  setup, and real-time thread priority demotion.

<details>
<summary>Why staged bring-up loads the arm controller inactive and demotes background threads</summary>

After `robot-hardware` starts, `deployment.operate.bringup` loads and configures
`arm_forward_velocity_controller` inactive while `start_control_controllers` stays `false`.
This creates fresh disabled-state feedback without claiming command interfaces or activating motion.
Mode transitions fail closed when the velocity controller is absent.

Bring-up then demotes the controller manager's background threads.
`libfranka` raises the thread that opens the robot connection to the top real-time priority, and
child threads inherit that priority and starve kernel housekeeping threads on their CPU.
Only the 1 kHz control loop keeps top priority.
Threads at lower real-time priorities stay untouched.
Restarting `robot-hardware` outside staged bring-up skips both steps.

</details>

## Steps at a glance

| Step                                   | Goal                                                                       | Gate before continuing                                     |
| -------------------------------------- | -------------------------------------------------------------------------- | ---------------------------------------------------------- |
| 1. Check host, display, and bundle     | Set DDS buffers, test RViz, load a Release Bundle if needed, review config | Display renders and site config matches this physical cell |
| 2. Release prior owners and preflight  | Stop any prior stack in order, preview bring-up, and pass host preflight   | No prior owner running and preflight passes without bypass |
| 3. Execute staged bring-up (disarmed)  | Start all 11 services with `--confirm-exclusive-ownership`                 | All services stay up with no unexpected motion             |
| 4. Verify disarmed readiness           | Confirm live cameras, calibration, ESDF, tracks, and inactive arm          | Fresh, consistent data and no active command ownership     |
| 5. Authorize bounded motion            | Enable one control mode at a time under supervision                        | Operator approval and readiness remain valid               |
| 6. Recover, shut down, or roll back    | Handle faults safely, stop disarmed, and collect evidence or roll back     | Safe disarmed shutdown and no overlapping owners           |

## Step 1. Check host buffers, display access, and artifacts

Set the site and Compose paths for this run:

```bash
SITE_DIR=/srv/rpp/sites/<name>-real
COMPOSE="$SITE_DIR/rendered/compose.yaml"
```

1. Configure the host DDS receive buffer to 4 MB so CycloneDDS does not drop RGB-D frames:

   ```bash
   echo -e "net.core.rmem_max=4194304\nnet.core.rmem_default=4194304" \
     | sudo tee /etc/sysctl.d/90-rpp-dds.conf >/dev/null
   sudo sysctl --system
   ```

2. Run the [isolated RViz display test](cli-and-runtime-reference.md#rviz-display-test-no-robot-bringup)
   from the local graphical desktop session.
   Confirm a visible grid and responsive window, then close it.
   Never run `xhost +`.
3. In Franka Desk, enable FCI, unlock the brakes, and re-initialize the Franka Hand if it was
   power-cycled.

<details>
<summary>Production cutover: load a verified Release Bundle and record rollback baseline</summary>

If you are deploying a frozen candidate from [pre-cutover acceptance](pre-cutover.md) instead of
locally built images:

```bash
SITE_DIR="$HOME/rpp-cutover/trial-01"
BUNDLE="/path/to/verified-candidate"
test ! -e "$SITE_DIR" && mkdir -p "$SITE_DIR"

docker image ls --no-trunc > "$SITE_DIR/images-before.txt"
python3 -m deployment.release.verify_bundle --bundle "$BUNDLE" --load-images
```

Record your existing baseline's source revisions, installed overlays, launch commands, configuration,
models, calibration files, and device mapping so you can roll back as one unit.
Pin the immutable image IDs from the bundle manifest in `$SITE_DIR/site.yaml`, verify local model
files against the candidate hashes, and render `$SITE_DIR/rendered/compose.yaml` following
[Step 3 of install and configure a site](new-site.md#step-3-build-the-matching-real-hardware-site-delta-over-step-2).

</details>

<details>
<summary>Pre-bring-up configuration review checklist</summary>

Verify these items in `$SITE_DIR` before running preflight:

| Location                                                      | Required check                                                                                                                 |
| ------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------ |
| `site.yaml`: `images`                                         | Exact immutable image IDs from the Release Bundle (for cutover) or local release tags                                          |
| `site.yaml`: robot launch arguments                           | Robot IP, namespace, prefix, `use_fake_hardware: false`, and `start_control_controllers: false`                                |
| `site.yaml`: `ros`                                            | Domain ID, discovery policy, and an approved `dds.xml` at the referenced path                                                  |
| `site.yaml`: `services.*.devices` and `groups`                | Concrete USB and video camera nodes, GPU render nodes, D405 nodes, and numeric host GIDs                                       |
| `site.yaml`: `user` and CPU masks                             | Matching non-root UID and GID, writable private directories, and isolated CPUs reserved for control                            |
| `site.yaml`: `paths.semantic_models`                          | Existing YOLO26 OpenVINO model directory with reviewed checksums                                                               |
| `site.yaml`: `gui`                                            | Local display, valid Xauthority cookie (recheck after desktop logouts; never commit), and X11 socket                           |
| `bundle/config/cameras.yaml` and `bundle/config/calibration/` | RealSense SDK serials (for D405, use the SDK serial, not the USB descriptor serial), factory calibration, and tag poses        |
| `bundle/config/nodes/gripper.yaml`                            | `home_on_start: false` (treat gripper homing as a separate supervised step, not a preflight bypass)                            |
| `bundle/config/nodes/action-executor.yaml`                    | `prepare_on_start: false`, with reviewed topics, controllers, and limits                                                       |
| Native node YAML                                              | Approved speed, force, freshness, and geometry limits; never weaken guards to obtain readiness                                 |

Isolated real-time CPUs may be absent from your shell's affinity mask even while online.
Preflight checks `/sys/devices/system/cpu/online`, so do not move control threads onto background
CPUs to silence a shell affinity warning.

</details>

## Step 2. Release prior owners, preview bring-up, and pass preflight

If a previous stack owns the robot or cameras on this host, stop it first (expand the checklist
below).
Then preview the startup sequence and run host preflight:

```bash
python3 -m deployment.operate.bringup --compose "$COMPOSE"
python3 -m deployment.operate.preflight --compose "$COMPOSE"
```

Preflight fails on missing images, files, or devices, mismatched accelerator groups, invalid
CPU masks, unsafe startup flags, or another running RPP Compose project.
If preflight fails, stay disarmed and fix every reported error before continuing.

<details>
<summary>If replacing an existing stack: stop prior owners in order</summary>

Establish the approved stopped and disarmed state, confirm the payload and test area are safe, and
stop prior owners in reverse order:

1. Manipulation command sources and operator UIs.
2. Standalone gripper clients, action executor, and IK command providers.
3. Semantic perception, geometry, calibration, and camera capture or adapters.
4. Robot hardware owner last, after all command sources have stopped.

Confirm every descendant process exited and no prior publishers remain before running preflight.
Never unload drivers or rebind cameras while an owner is running.

</details>

## Step 3. Execute staged bring-up (disarmed)

Run staged bring-up only after Step 2 passes, the operator confirms no prior owner remains, and the
physical emergency stop is within reach:

```bash
python3 -m deployment.operate.bringup \
  --compose "$COMPOSE" \
  --execute \
  --confirm-exclusive-ownership
docker compose -f "$COMPOSE" ps
```

The runner stops at the first failed stage and leaves earlier services running for inspection.
Container running state (`--wait`) proves only that containers started, not that ROS nodes are
ready.

## Step 4. Verify disarmed readiness without motion

Check every subsystem over a bounded observation window in the RViz **Manipulation** panel and
read-only ROS checks before authorizing any motion.
If RViz runs on a separate desktop workstation, start it with `scripts/rpp_operator_panel.sh`.
Stop before motion if any gate fails.

| Subsystem                    | Required state before motion                                                                                                                        |
| ---------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------- |
| Controller manager           | Hardware initialized without faults, state broadcasters active, and `arm_forward_velocity_controller` configured **inactive**                       |
| Real joint and gripper state | Finite measurements, expected joint names, continuously fresh stamps, and the gripper has not moved                                                 |
| Cameras                      | All five streams live with fresh color, depth, and info.                    |
| Calibration                  | All four exterior cameras reach `ACCEPTED` and publish `<role>_link` transforms on `/tf_static` with no duplicate TF authority                      |
| Geometry and semantics       | Fresh `/field/esdf` and `/field/tsdf` with `mask_applied` following measured joints, and fused tracks on `/multiview_semantic_surflet_fusion/tracks`|
| Executor and mode manager    | No trajectory or mode transition active, no unintended prepare or activation, and mode manager in `independent`                                     |
| UI and ownership             | RViz shows the real robot and frames with no motion enabled, and no duplicate node, service, or competing gripper clients exist                     |

<details>
<summary>Read-only ROS 2 inspection helper (ros_read)</summary>

Plain `docker compose exec` does not inherit the rendered middleware environment.
Use this helper to run bounded read-only ROS 2 commands inside `robot-hardware` with the
environment from `/etc/rpp/runtime.json`:

```bash
ros_read() {
  docker compose -f "$COMPOSE" exec -T robot-hardware /bin/bash -c \
    'source /opt/ros/jazzy/setup.bash && source /opt/rpp/setup.bash && exec python3 - "$@"' \
    rpp-inspect "$@" <<'PY'
import json
import os
import sys
with open("/etc/rpp/runtime.json", encoding="utf-8") as stream:
    environment = dict(os.environ)
    environment.update(json.load(stream)["environment"])
os.execvpe("timeout", ["timeout", "10", "ros2", *sys.argv[1:]], environment)
PY
}

ros_read node list
ros_read control list_controllers -c /panda_umi/controller_manager
ros_read control list_hardware_components -c /panda_umi/controller_manager
ros_read topic echo /panda_umi/franka/joint_states --once --field header \
  --qos-reliability best_effort
ros_read topic echo /panda_umi/franka/joint_states --once --field position \
  --qos-reliability best_effort
ros_read service call /mode_orchestrator/get_status std_srvs/srv/Trigger '{}'
```

`get_status` is passive.
Never call `prepare`, `start_inference`, recovery, or homing services as readiness probes.

</details>

## Step 5. Authorize bounded motion

Select one control mode at a time from the RViz **Manipulation** panel only after Step 4 passes.
For a formal cutover, record operator approval, selected mode, task duration, speed and force
limits, workspace bounds, and stop method before enabling commands.
Never use a motion run to check whether camera mapping is correct.

## Step 6. Recover faults, shut down, and roll back

### Recover the control chain

If mode transitions report `fault` (such as `Executor feedback did not converge`) or after
`robot-hardware` restarts, recreate the control chain in bring-up order (`constraint-control`,
`action-executor`, `mode-manager`, then `manipulation`):

```bash
python3 -m deployment.operate.recover --compose "$COMPOSE"            # preview
python3 -m deployment.operate.recover --compose "$COMPOSE" --execute --confirm-robot-stopped
```

Add `--include-robot-hardware` to recreate `robot-hardware` first and reload the arm controller
inactive.
Stop the active motion mode before running `--include-robot-hardware`.
The command refuses to run while the arm controller is active (unless you pass
`--hardware-unresponsive`) because stopping `robot-hardware` under an active controller latches a
`communication_constraints_violation` reflex.
If a reflex is already latched, clear it in Franka Desk before retrying.

<details>
<summary>Troubleshooting checklist</summary>

| Situation                                                     | Action                                                                                                                                                                   |
| ------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| Host reboot                                                   | Rediscover camera devices and regenerate `xauthority` ([new host bring-up](new-host-bringup.md)), then render to a new directory and run `bringup`                       |
| Mode switch fails or `Executor feedback did not converge`     | `python3 -m deployment.operate.recover --compose "$COMPOSE"` (preview), then add `--execute --confirm-robot-stopped`                                                     |
| Franka reflex latched (`communication_constraints_violation`) | Clear the reflex in Franka Desk, then run `recover --include-robot-hardware --execute --confirm-robot-stopped`                                                           |
| Gripper shows invalid width                                   | Re-initialize the Franka Hand in Franka Desk, then run `recover --include-robot-hardware --execute --confirm-robot-stopped`                                              |
| RViz `Invalid MIT-MAGIC-COOKIE-1`                             | Regenerate `xauthority` ([host GUI credentials](new-host-bringup.md#step-4-generate-host-gui-credentials)), then run `docker compose -f "$COMPOSE" up -d --no-deps operator-ui` |

</details>

### Shut down cleanly and roll back if needed

Stop motion and confirm the safe disarmed state first, then shut down the containers (this is a
process shutdown, not an emergency stop):

```bash
docker compose -f "$COMPOSE" down --timeout 20 --remove-orphans
```

Do not pass `-v`.
Keep state, cache, and configuration files intact for inspection.

<details>
<summary>Collect trial evidence and roll back to a prior stack</summary>

Before shutting down a cutover trial, capture container state and logs:

```bash
docker compose -f "$COMPOSE" ps > "$SITE_DIR/containers-after.txt"
docker compose -f "$COMPOSE" logs --no-color > "$SITE_DIR/containers.log"
```

Record the candidate manifest, image IDs, model and config hashes, device mapping, observed rates
and ages, calibration results, controller states, operator name, and pass or fail notes.
Never store authentication cookies or secrets in evidence.

After the candidate containers and all descendant processes exit, roll back in three steps:

1. Verify and load the previous Release Bundle only after the candidate stack has stopped.
2. Restore the previous configuration, model, and calibration files as one unit.
3. Restart only the previous owners.

If safe state or ownership is uncertain, keep the robot stopped and escalate.
Never run two stacks at the same time.

</details>

## Related guides

- [Deployment on a physical robot](README.md). Full step-by-step deployment index.
- [Install and configure a site](new-site.md). Camera configuration, simulated validation, and
  real-hardware site delta.
- [New host bring-up](new-host-bringup.md). Fresh workstation OS setup and transferring prebuilt
  images from another host.
- [Pre-cutover acceptance](pre-cutover.md). Offline automated acceptance checks and Release Bundle
  packaging.
- [CLI and runtime reference](cli-and-runtime-reference.md). Complete CLI, profile, probe, and
  qualification reference.
