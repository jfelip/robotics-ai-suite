# Deployment CLI and runtime reference

Command, profile, image family, hardware probe, and runtime reference for the `deployment/` tooling.
For the package layout and accelerator schema, see [deployment/README.md](../../deployment/README.md).
For step-by-step setup and bring-up workflows, start at
[deployment on a physical robot](README.md).

## Image families

[runtime.sources.yaml](../../deployment/runtime.sources.yaml) is the single source of truth for
pinned third-party repositories (`repositories`), the RPP repo and external `sources` exported
into each image family.

```bash
python3 -m deployment.build.build_runtime --family <family>
```

Nine families are defined:

| Image                     | Runtime coverage                                                                                |
| ------------------------- | ----------------------------------------------------------------------------------------------- |
| `rpp-orchestration:0.1.0` | Action executor, manipulation coordinator, and mode manager                                     |
| `rpp-calibration:0.1.0`   | Online camera calibration                                                                       |
| `rpp-ui:0.1.0`            | Robot and operator RViz and custom plugins                                                      |
| `rpp-control:0.1.0`       | Franka hardware, gripper, controller plugins, and Policy Execution Guardrails (PEG)             |
| `rpp-simulation:0.1.0`    | Physics simulation (`physics_sim`, MuJoCo 4, PyBullet), SAPIEN renderer, simulated `ros2_control` |
| `rpp-capture:0.1.0`       | USB RealSense capture (`rpp_camera_capture`: D455 and D405) and compressed policy streams       |
| `rpp-perception:0.1.0`    | Semantic vision fusion and TSDF/ESDF scene geometry                                             |
| `rpp-pi05:0.1.0`          | Pi0.5 VLA runtime (`fr3_vla`) with hash-locked inference dependencies                           |
| `rpp-dev:0.1.0`           | Full developer workspace image for the VS Code dev container and integration test runner        |


## CLI command index

Run these modules from the repository root with `python3 -m <module>`:

| Module                                 | Purpose                                                                           |
| -------------------------------------- | --------------------------------------------------------------------------------- |
| `deployment.render.repo_manifests`     | Emit the `vcstool` import list for pinned third-party repositories                |
| `deployment.render.prepare_site`       | Seed an editable site bundle (`config/`, `cameras/`, runtime directories)         |
| `deployment.render.camera_config`      | Validate `cameras.yaml` and render capture, calibration, and policy camera files  |
| `deployment.render.compose`            | Render `compose.yaml` and `runtime.json` from `site.yaml` and selected profiles   |
| `deployment.render.devcontainer`       | Render `.devcontainer/<project>/devcontainer.json` from `site.yaml`               |
| `deployment.build.build_runtime`       | Build one runtime or developer image family from `deployment/runtime.sources.yaml`|
| `deployment.build.build_all`           | Build all image families required by a site                                       |
| `deployment.operate.preflight`         | Run read-only host, mount, device, image, and ownership checks                    |
| `deployment.operate.bringup`           | Preview or execute staged container bring-up                                      |
| `deployment.operate.recover`           | Recreate the control chain (and optionally `robot-hardware`) after a fault        |
| `deployment.qualify.compose_smoke`     | Run isolated Compose fake-hardware validation on ROS domain 219                   |
| `deployment.qualify.camera_integration`| Run isolated `memfd` camera, TSDF/ESDF, and calibration checks on ROS domain 218  |
| `deployment.qualify.gpu_model_tests`   | Run bounded CPU vs. Intel GPU YOLO26 OpenVINO model checks in a no-motion window  |
| `deployment.release.acceptance`        | Run all offline pre-cutover acceptance suites and write `acceptance.json`         |
| `deployment.release.release_bundle`    | Freeze a checksum-covered Release Bundle and optional Docker image archive        |
| `deployment.release.verify_bundle`     | Verify Release Bundle checksums and optionally load archived images               |


## Runtime stages and contracts

### Ordered bring-up: single entry point

There is one rendered Compose file per site.
Use `deployment.operate.bringup` as the single operational entry point.
Bring-up runs these stages in order and skips any stage absent from the rendered bundle:

| Stage | Image family                     | Services                                | Role                                                                                                                 |
| ----- | -------------------------------- | --------------------------------------- | -------------------------------------------------------------------------------------------------------------------- |
| `0`   | `rpp-simulation`                 | `sim-scene`                             | Simulation only. Replaces `camera-capture` and physical robot hardware                                               |
| `1`   | `rpp-capture`                    | `camera-capture`                        | Real hardware USB RealSense capture for exterior cameras and wrist D405                                              |
| `2`   | `rpp-control` / `rpp-simulation` | `robot-hardware`                        | `ros2_control` and gripper node. Real hardware loads arm controller inactive, simulation activates it                |
| `2a`  | `rpp-capture`                    | `policy-cameras`                        | 320x180 compressed images for VLA policy input and D405 TF after robot TF is available                                            |
| `2b`  | `rpp-control` / `rpp-simulation` | `env-colliders`                         | Static table and cell obstacle feed for `constraint-control`                                                         |
| `3`   | `rpp-calibration`                | `online-calibration`                    | AprilTag extrinsic calibration publishing `<role>_link` transforms on `/tf_static`                                   |
| `4`   | `rpp-perception`                 | `scene-geometry`, `semantic-perception` | Live TSDF and ESDF distance field (`/field/esdf`) and OpenVINO YOLO26 multi-view tracks                              |
| `5`   | `rpp-ui`                         | `operator-ui`                           | Operator RViz with the **Manipulation** panel, 3D scene view, and live camera feeds                                  |
| `6a`  | `rpp-control`                    | `constraint-control`                    | 1 kHz differential IK and Policy Execution Guardrails (PEG) after scene geometry starts                              |
| `6b`  | `rpp-orchestration`              | `action-executor`, `mode-manager`       | Action chunk streaming and control mode arbitration                                                                  |
| `6c`  | `rpp-orchestration`              | `manipulation`                          | Pick-and-place state machine (`IDLE`, `PICKING`, `HELD`, `PLACING`, `HOMING`) and grasp planner                      |
| `7`   | `rpp-pi05`                       | `pi05-policy`                           | Opt-in Pi0.5 VLA runtime (`--profile vla`). `fr3-controllers` loads impedance controller inactive on real hardware   |

`robot-viewer` (`rpp-ui`) is opt-in and never started by default bring-up.

```bash
# Preview startup order without running Docker or touching devices.
python3 -m deployment.operate.bringup --compose /srv/rpp/sites/<name>/rendered/compose.yaml

# Execute after preflight passes and exclusive hardware ownership is confirmed.
python3 -m deployment.operate.bringup --compose /srv/rpp/sites/<name>/rendered/compose.yaml \
  --execute --confirm-exclusive-ownership
```

Execution runs read-only host preflight, rejects startup if another Compose project is running on
the host, and runs `docker compose up --no-deps --no-build --pull never --wait` per stage.
On physical hardware, bring-up configures `arm_forward_velocity_controller` inactive immediately
after `robot-hardware` starts and runs `deployment/operate/background_threads.py` to demote
non-control threads.
Never substitute plain `docker compose up` because it bypasses ownership checks, preflight, and
inactive controller setup.

### Simulated hardware

Set `hardware: simulated` in `site.yaml` to run the same stack against the simulator instead of
physical hardware.
The renderer swaps `camera-capture` for `sim-scene` and switches `robot-hardware` from
`robot_driver_real.launch.py` to `sim_control.launch.py` on `rpp-simulation`.
Every other service runs unchanged with `use_sim_time:=true`.

| Real service         | Simulated equivalent                                                                                                                                                                                                                          |
| -------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `camera-capture`     | `sim-scene`: MuJoCo 4 (default) or PyBullet physics (`/clock`, `/physics_sim/simulation_state`, `/physics_sim/panda_umi/{arm,gripper}/joint_states`, F/T wrench), optical TFs, and SAPIEN RGB-D streams (`848x480` pole + `424x240` wrist D405 at 30 Hz) |
| `robot-hardware`     | `robot-hardware` (`sim_control.launch.py` on `rpp-simulation`): waits for `/clock` and simulated arm joint states, then starts `ros2_control_node` (`TopicBasedHardwareInterface`), `robot_state_publisher`, and `sim_gripper_bridge`           |
| `online-calibration` | Runs unchanged against simulated table AprilTags, publishing calibrated `<role>_link` transforms on `/tf_static`                                                                                                                              |

The `sim-manipulation` profile selects `sim-scene`, `robot-hardware`, `env-colliders`,
`online-calibration`, `scene-geometry`, `semantic-perception`, `constraint-control`,
`action-executor`, `mode-manager`, `manipulation`, and `operator-ui`.
The `simulation` profile adds `policy-cameras`, and combining with `--profile vla` adds
`pi05-policy`.
In simulation, bring-up waits for `arm_forward_velocity_controller` to become active after Stage `2`
before starting Stage `2b`.
If activation fails, bring-up recreates only `robot-hardware` up to three times while leaving
`sim-scene` running.

### Runtime and isolation contract

- Application arguments and ROS or DDS settings come from site and native YAML.
  `runtime.json` is generated and commands run as argument arrays without a shell.
- Runtime containers run non-root, read-only, and capability-dropped, and never build or install
  packages.
  Only control services receive real-time scheduling capabilities and limits.
- Shared camera FD sockets use `/run/rpp/camera_shm` through an explicit narrow bind mount and
  matching UID, never host IPC or a full `/dev` mount.
- GUI credentials and the X11 socket mount only into GUI services.
- Restart policy is `no` with size-bounded logs so restarting a failed service or resuming motion is
  always an operator action.
- Compose `depends_on` uses `service_started` for ordering, not ROS readiness.
  Freshness checks, diagnostics, and acknowledged mode handoffs enforce readiness.

## Pi0.5 VLA deployment

VLA is opt-in.
`--profile vla` adds `pi05-policy`, policy cameras, control, the action executor, mode manager, and
(on real hardware) the one-shot inactive FR3 impedance-controller spawner (`fr3-controllers`).
Combine `--profile vla` with `--profile full` on real hardware or `--profile simulation` on
simulated sites when the rest of the stack and operator UI are needed.

1. Build `perception`, then build `pi05` with
   `python3 -m deployment.build.build_runtime --family pi05`.
   Because builds export committed Git revisions, commit source changes before building.
2. Supply an exported Pi0.5 OpenVINO model directory, set `paths.pi05_model` and
   `images.pi05: rpp-pi05:0.1.0` in `site.yaml`, and configure `services.pi05-policy` with a
   reviewed CPU mask and `accelerators: [gpu]`.
   Declare the GPU render device and numeric group under `accelerators.gpu`.
   The seeded config uses `device: GPU` and `model: /models/pi05`.
3. Seed the config bundle with `prepare_site` (pass `--simulation` for simulated sites), or copy
   `pi05_deployment.example.yaml` and `pi05_runtime.yaml` into `bundle/config/` as
   `pi05_deployment.yaml` and `pi05_runtime.yaml`.
   New real-hardware bundles default to `headless: true`, `dry_run: true`, and `auto_complete: true`.
   New simulated bundles default to `dry_run: false`.
4. Render with `--profile vla` (combined with `--profile full` or `--profile simulation`), check
   with `docker compose ... config --quiet` and `deployment.operate.preflight`, and preview bring-up.

**Homing safety warning.** The seeded `pi05_runtime.yaml` sets `homing_bypass_peg: true`, so startup
homing (which runs before every non-dry-run start) and `auto_complete` homing bypass PEG collision
filtering even when policy filtering is enabled.
Before setting `dry_run: false` on a physical robot, either explicitly authorize unfiltered homing
motion or set `homing_bypass_peg: false` to route homing through PEG.
Setting `auto_complete: false` disables only completion-triggered homing, not startup homing.

The policy always starts disarmed.
Ensure all other motion producers are disarmed and controller ownership is exclusive before starting
inference.
See [VLA policies](../development/vla-policies.md) for runtime architecture,
[control services](../development/vla-policies.md#control-services), model export, and native usage.

## Hardware probes and isolated checks

### GPU qualification status

The `perception` image pins the Intel GPU user-space dependencies, and `site.example.yaml` records
`qualification.gpu: accepted-with-waivers`.
Bounded verification covers explicit `GPU.0` execution on Intel Arc B390, device-denial behavior,
and CPU vs. GPU semantic comparison.
Representative semantic accuracy at production confidence, sustained and concurrent thermal or
memory qualification, and real-time control timing impact remain site-specific validation gates.

### Bounded GPU model tests

Capture requires the Intel Level Zero GPU driver (`libze-intel-gpu1`), not only the Level Zero
loader or OpenCL runtime.
Before hardware cutover, run the camera-free driver and SYCL discovery probe:

```bash
docker run --rm --network none --device /dev/dri/renderD128 \
  --group-add "$(stat -c %g /dev/dri/renderD128)" \
  -v "$PWD/deployment/qualify/probes/capture_gpu_probe.py:/probe.py:ro" \
  --entrypoint python3 rpp-capture:0.1.0 /probe.py
```

Confirm a no-motion window before running GPU inference tests because containers share the physical
GPU with any running stack:

```bash
python3 -m deployment.qualify.gpu_model_tests \
  --no-motion-window-confirmed \
  --render-device /dev/dri/renderD128 \
  --observation-dir /path/to/your-recorded-images \
  --semantic-models /path/to/yolo26 \
  --output /path/to/new-gpu-test-evidence
```

`--observation-dir` points to recorded images you supply (not stored in this repository).
Only the selected render node and its numeric group are exposed.
The tests run sequentially with bounded CPU, memory, and time limits and no network, robot, or
camera device access.
They verify OpenVINO `EXECUTION_DEVICES`, rejection when the render node is absent, and semantic
inference on explicit `CPU` and `GPU` with CPU fallback disabled.

### RViz display test: no robot bringup

Run this check from a terminal inside the local graphical desktop session using its active
`DISPLAY` and `XAUTHORITY`.
Under Wayland, RViz uses Xwayland and the authority file usually lives under `/run/user/<uid>/`.
Do not use an SSH-forwarded `localhost:10.0` display, run `xhost +`, or run the container as `root`.

```bash
test -n "$DISPLAY" && test -r "$XAUTHORITY"
xdpyinfo -display "$DISPLAY" >/dev/null
```

```bash
(
  set -euo pipefail
  auth_dir=$(mktemp -d)
  trap 'rm -f "$auth_dir/Xauthority"; rmdir "$auth_dir"' EXIT
  touch "$auth_dir/Xauthority"
  chmod 600 "$auth_dir/Xauthority"
  xauth -f "$XAUTHORITY" nlist "$DISPLAY" |
    sed 's/^..../ffff/' |
    xauth -f "$auth_dir/Xauthority" nmerge -
  test -s "$auth_dir/Xauthority"

  docker run --rm --name rpp-rviz-display-test \
    --network none --read-only --cap-drop ALL \
    --security-opt no-new-privileges \
    --user "$(id -u):$(id -g)" \
    --tmpfs /tmp:rw,nosuid,nodev,size=512m \
    --mount type=bind,src=/tmp/.X11-unix,dst=/tmp/.X11-unix,readonly \
    --mount "type=bind,src=$auth_dir/Xauthority,dst=/tmp/rviz.xauth,readonly" \
    --env DISPLAY --env XAUTHORITY=/tmp/rviz.xauth \
    --env QT_X11_NO_MITSHM=1 --env LIBGL_ALWAYS_SOFTWARE=1 \
    --env ROS_DOMAIN_ID=219 --env ROS_HOME=/tmp/ros --env ROS_LOG_DIR=/tmp/ros \
    --entrypoint /bin/bash rpp-ui:0.1.0 \
    -c 'source /opt/ros/jazzy/setup.bash && source /opt/rpp/setup.bash && exec rviz2 -f world'
)
```

For hardware-accelerated RViz in a site, add `accelerators: [gpu]` under `services.operator-ui`
(and `services.robot-viewer` if used), re-render, and recreate only those UI services.

Pass criterion: an RViz window opens on the desktop with a rendered grid and responsive mouse
input.
To verify the operator panel as well, add
`-d /opt/rpp/share/object_manipulation_primitives/config/manipulation_operator.rviz`.

### Isolated integration checks

Run individual offline qualification checks without starting a live robot stack (all three are also
run by [pre-cutover acceptance](pre-cutover.md)):

```bash
# Fake-hardware Compose smoke check on ROS domain 219 (requires control + orchestration images).
python3 -m deployment.qualify.compose_smoke --site /srv/rpp/sites/<name>/bundle

# Synthetic memfd camera, TSDF/ESDF, and AprilTag/robot-mask check on ROS domain 218
# (requires capture, perception, and calibration images).
python3 -m deployment.qualify.camera_integration --with-calibration-mask \
  --output /path/to/new-test-evidence
```

## ROS 2 CLI inside containers

Every button in the RViz **Manipulation** panel maps directly to ROS 2 parameters and services on
`/manipulation_coordinator`.
Use these commands for scripting, headless runs, or container diagnostics.

### Docker `ros()` helper

`docker compose exec` does not inherit the rendered ROS environment.
Load the environment variables from `sites/sim-manipulation/rendered/runtime.json` (or your site's
`rendered/runtime.json`) with this shell helper:

```bash
C="docker compose -f sites/sim-manipulation/rendered/compose.yaml"
ros() {  # ros <container> <command>
  local envs=()
  while IFS= read -r e; do envs+=(-e "$e"); done < <(
    python3 -c 'import json; [print(f"{k}={v}") for k, v in json.load(open("sites/sim-manipulation/rendered/runtime.json"))["environment"].items()]')
  $C exec -T "${envs[@]}" "$1" bash -lc "source /opt/ros/jazzy/setup.bash; source /opt/rpp/setup.bash 2>/dev/null; $2"
}
```

### Pick and place with ROS 2 services

The simulated table objects are `apple`, `banana`, `bowl`, and `cup`.
The placement areas are `blue` and `black`.

```bash
ros manipulation "ros2 param set /manipulation_coordinator requested_object_id cup"
ros manipulation "ros2 service call /manipulation_coordinator/pick std_srvs/srv/Trigger"
# Wait until operation_state is HELD, then:
ros manipulation "ros2 param set /manipulation_coordinator requested_placement_area black"
ros manipulation "ros2 service call /manipulation_coordinator/place std_srvs/srv/Trigger"
# Check progress:
ros manipulation "ros2 param get /manipulation_coordinator status_message"
```

### Check perception and control inputs

Before starting a pick, verify that the live topics and controllers are active:

```bash
ros robot-hardware "timeout 20 ros2 topic hz /field/esdf --window 4"                 # ESDF volume is publishing
ros robot-hardware "timeout 20 ros2 topic hz /panda_umi/joint_states --window 20"    # joint states are publishing
ros robot-hardware "ros2 control list_controllers -c /panda_umi/controller_manager"  # arm_forward_velocity_controller active
ros semantic-perception "timeout 90 ros2 topic echo /multiview_semantic_surflet_fusion/tracks --once | grep class_name"
```

The tracks list `apple`, `banana`, and `cup` from the four pole cameras.
