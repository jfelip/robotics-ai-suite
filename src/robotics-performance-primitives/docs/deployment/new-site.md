# Install and configure a site

A site is a host configuration that renders the Docker Compose services used to start perception,
action, and visualization on your system.
Every RPP Compose deployment runs from one Compose file rendered from a site.

A site has two parts:

- **Site file (`site.yaml`).** One YAML file that defines container images, host paths, ROS
  settings, device nodes, CPU masks, and per-service launch arguments.
- **Site directory.** The supporting files referenced by `site.yaml`, including the camera registry
  (`bundle/config/cameras.yaml`), rendered camera configs, DDS configuration, semantic models, and
  GUI credentials.

Build your deployment in three progressive steps:

1. **Configure the cameras** for your physical cell (`cameras.yaml`).
2. **Build and validate a simulated site** on this host to verify images, GPU acceleration,
   perception, guardrails, and RViz before touching physical hardware.
3. **Build the matching real-hardware site** as a delta over the simulated site, reusing the six
   runtime images and host settings already verified in Step 2.

A site file can also include a `development` section for generating the VS Code dev container with
[devcontainer.py](../../deployment/render/devcontainer.py).
The deployment renderer ignores that section, so development settings never alter a release bundle.
See the [dev container guide](../development/devcontainer.md) for the default `sim-dev` site.

## Step 1. Configure the cameras

Camera identities and stream profiles belong to the site in `cameras.yaml`.
Start from [cameras.example.yaml](../../deployment/config/cameras.example.yaml) and record your
cell's physical cameras before building the real site:

```bash
mkdir -p /srv/rpp/sites/<name>
cp deployment/config/cameras.example.yaml /srv/rpp/sites/<name>/cameras.yaml
```

Edit `/srv/rpp/sites/<name>/cameras.yaml` for your rig:

- Map each camera's RealSense SDK serial (from
  `ros2 run rpp_camera_capture camera_capture_node --list-devices`, not the USB descriptor serial)
  to its cell role (`front_yp`, `back_yp`, `front_yn`, `back_yn`, and `wrist`).
- Set the color and depth profiles (reference rig: `1280x720x15` for the four D455 exterior cameras
  and `424x240x30` color-only for the wrist D405).
- Keep `inputs.online_calibration: calibration/online.yaml`.
  If you use custom table AprilTags or poses, see
  [AprilTag calibration targets](calibration-tags.md).

Validate the camera registry against the schema (no hardware access is required):

```bash
python3 -m deployment.render.camera_config \
  --config /srv/rpp/sites/<name>/cameras.yaml
```

You will copy this validated `cameras.yaml` into your real-hardware site bundle in Step 3.
If your rig uses a non-USB transport such as GMSL, make sure the capture node publishes
standard `sensor_msgs/Image` and `sensor_msgs/CameraInfo` (or `rpp_camera_msgs` shared-memory)
topics on the same prefixes.

<details>
<summary>Generated camera configuration files</summary>

When rendered with `--output`, `deployment.render.camera_config` produces four files:

| Generated file              | Consumer                                                                                                 |
| --------------------------- | -------------------------------------------------------------------------------------------------------- |
| `camera-capture.yaml`       | `rpp_camera_capture` `--ros-args --params-file` (USB RealSense serials, profiles, `/run/rpp/camera_shm`) |
| `online-calibration.yaml`   | `online-calibration` launch `config` argument                                                            |
| `policy-camera-launch.yaml` | `policy-cameras` launch `deployment_config` argument (`panda_umi_description` `cameras.launch.py`)       |
| `manifest.yaml`             | Effective bundle hash and configured camera identities                                                   |

</details>

## Step 2. Build and validate the simulated site

Build and run a simulated site on the target host first so you verify the container images, GPU
acceleration, perception pipeline, guardrails, and RViz without connecting physical hardware.

### 2.1 Seed the simulated site directory

Create a simulated site directory, seed its config bundle with `--simulation`, and copy the
simulated site template and loopback DDS profile. **Make sure to replace `<name>` with your 
site name.**

```bash
SIM_SITE=/srv/rpp/sites/<name>-sim
mkdir -p "$SIM_SITE/models/semantic"
python3 -m deployment.render.prepare_site --simulation --output "$SIM_SITE/bundle"
cp deployment/config/site.sim-manipulation.example.yaml "$SIM_SITE/site.yaml"
cp deployment/config/cyclonedds.xml "$SIM_SITE/dds.xml"
```

`prepare_site` exports pinned native controller, gripper, calibration, and RViz configs, creates a
default camera bundle, and creates private runtime and state directories.

<details>
<summary>How prepare_site handles controller YAML blocks</summary>

During seeding, `prepare_site` merges disjoint ROS `/**` blocks in controller source YAML into one
mapping.
If it finds conflicting duplicate controller or parameter keys, it fails instead of silently
dropping earlier values.

</details>

### 2.2 Set host values in `site.yaml`

Find your host user IDs and accelerator device groups:

```bash
id -u; id -g
stat -c '%g %n' /dev/dri/renderD128     # GPU group ID for accelerators.gpu.group
ls -l /dev/accel/ 2>/dev/null           # NPU node, if present
lsmod | grep intel_vpu                  # NPU kernel driver
```

Update `$SIM_SITE/site.yaml` with your host values:

- Set `user.uid` and `user.gid` to match `id -u` and `id -g`.
- Set `accelerators.gpu` (device node and numeric group ID) and, if your host has an Intel NPU, set
  `accelerators.npu` with `required: true`.
  Each service references an accelerator by name (such as `accelerators: [gpu]`) instead of
  repeating device paths.
  See [accelerator devices](../../deployment/README.md#accelerator-devices) for the schema.
- Set `gui.display` to your local desktop `$DISPLAY` and generate `$SIM_SITE/bundle/secrets/xauthority`
  (see [host GUI credentials](new-host-bringup.md#step-4-generate-host-gui-credentials)).
- Populate `$SIM_SITE/models/semantic` with your exported OpenVINO YOLO26 semantic models (or point
  `paths.semantic_models` at an existing verified directory).

<details>
<summary>Top-level sections of site.yaml</summary>

| Section        | Purpose                                                                                                   |
| -------------- | --------------------------------------------------------------------------------------------------------- |
| `hardware`     | `real` (default) or `simulated`                                                                           |
| `ros`          | ROS domain ID, middleware, discovery range (`SUBNET` on a robot, `LOCALHOST` in simulation), and DDS file |
| `user`         | Numeric UID and GID that the containers run as                                                            |
| `paths`        | Config, camera, shared-memory socket, state, cache, and model directories                                 |
| `images`       | Container image tag or immutable image ID for each image family                                                     |
| `services`     | Per-service `cpuset`, `devices`, `groups`, `accelerators`, and `launch_arguments`                         |
| `gui`          | Desktop display, Xauthority file, and X11 socket for RViz and simulator windows                           |
| `accelerators` | Host GPU and NPU device nodes and owning group IDs verified by preflight                                  |

</details>

### 2.3 Build the image families

Build the seven image families from the pinned sources (skip this step if you already loaded
prebuilt images from a Release Bundle or another host):

```bash
for family in simulation capture control calibration perception orchestration ui; do
  python3 -m deployment.build.build_runtime --family "$family"
done
```

Six of these families (`capture`, `control`, `calibration`, `perception`, `orchestration`, `ui`) are
the exact images used by your real-hardware site in Step 3.
Repeat a family build whenever its source pins change.

<details>
<summary>Options for build_runtime</summary>

| Option                          | Effect                                                                             |
| ------------------------------- | ---------------------------------------------------------------------------------- |
| `--family NAME`                 | Required. Image family to build                                                    |
| `--build-network default\|host` | Network mode for the build (default: `default`)                                    |
| `--verify-only`                 | Export the pinned sources and print their revisions without running `docker build` |
| `--sources PATH`                | Use an alternate sources manifest instead of the pinned default                    |

</details>

### 2.4 Render, preflight, and test the simulated site

Render the Compose bundle into a new output directory, validate it, run host preflight, and bring up
the simulated stack:

```bash
python3 -m deployment.render.compose \
  --config "$SIM_SITE/site.yaml" \
  --output "$SIM_SITE/rendered" --profile sim-manipulation

docker compose -f "$SIM_SITE/rendered/compose.yaml" config --quiet
python3 -m deployment.operate.preflight --compose "$SIM_SITE/rendered/compose.yaml"
python3 -m deployment.operate.bringup --compose "$SIM_SITE/rendered/compose.yaml" \
  --execute --confirm-exclusive-ownership
```

Confirm that RViz opens, all four exterior cameras calibrate, ESDF and semantic tracks publish, and
a pick-and-place cycle succeeds (see the [simulated demo](../testing/simulated-demo.md)).
Stop the simulated stack before moving to Step 3:

```bash
docker compose -f "$SIM_SITE/rendered/compose.yaml" down --remove-orphans
```

## Step 3. Build the matching real-hardware site (delta over Step 2)

Once the simulated site checks out, create the matching physical-robot site.
Reuse the six runtime images already built in Step 2 (`capture`, `control`, `calibration`,
`perception`, `orchestration`, `ui`), your host `user.uid` and `user.gid`, `accelerators` settings,
semantic models, and GUI credentials.

Apply only the real-hardware delta:

### 3.1 Seed the real-hardware bundle and apply your camera registry

Run `prepare_site` without `--simulation`, then copy your Step 1 `cameras.yaml` (and any custom
`calibration/online.yaml`) into the bundle and render the camera configuration:

```bash
REAL_SITE=/srv/rpp/sites/<name>-real
mkdir -p "$REAL_SITE"
python3 -m deployment.render.prepare_site --output "$REAL_SITE/bundle"

cp /srv/rpp/sites/<name>/cameras.yaml "$REAL_SITE/bundle/config/cameras.yaml"
python3 -m deployment.render.camera_config \
  --config "$REAL_SITE/bundle/config/cameras.yaml" \
  --output "$REAL_SITE/bundle/generated-cameras"
```

<details>
<summary>Physical-hardware bundle differences</summary>
Omitting `--simulation` switches `prepare_site` to the physical cell configuration.
- `calibration/online.yaml` targets the physical table AprilTags instead of simulated cameras.
- `nodes/env-colliders.yaml` uses the simulator-free cell (`pick_and_sort_cell_scene.yaml`), real IK URDF
  (`panda_umi_real_ik.urdf`), and real table offset (`body_z_offsets_json: '{"pick_and_sort_table": -0.0205}'`).
- `pi05_deployment.yaml` defaults to `dry_run: true`.
</details>

### 3.2 Configure `site.yaml` for physical hardware

Copy [site.example.yaml](../../deployment/config/site.example.yaml) and your DDS profile into
`$REAL_SITE`:

```bash
cp deployment/config/site.example.yaml "$REAL_SITE/site.yaml"
cp deployment/config/cyclonedds.xml "$REAL_SITE/dds.xml"
```

Carry over your verified `user`, `accelerators`, `gui`, and `paths.semantic_models` values from
Step 2, set `paths.cameras: bundle/generated-cameras`, and apply the physical-hardware delta:

| Setting                                            | Simulated site (Step 2)          | Real-hardware delta (Step 3)                                                                                       |
| -------------------------------------------------- | -------------------------------- | ------------------------------------------------------------------------------------------------------------------ |
| `hardware`                                         | `simulated`                      | `real` (default; remove `simulation` from `images` and `sim-scene` from `services`)                                |
| `paths.cameras`                                    | `bundle/cameras`                 | `bundle/generated-cameras` (rendered from your Step 1 `cameras.yaml`)                                              |
| `ros.discovery_range`                              | `LOCALHOST`                      | `SUBNET` when remote operator tools connect, with your approved `dds.xml`                                          |
| `services.robot-hardware`                          | Simulated `ros2_control`         | Set `robot_ip`, isolated `cpuset` / `ros2_control_cpu_affinity`, `use_fake_hardware: false`, `start_control_controllers: false` |
| `services.camera-capture`                          | Replaced by `sim-scene`          | Map concrete `/dev/bus/usb/<bus>/<dev>` and `/dev/video*` camera paths and numeric `video` / `plugdev` group IDs   |
| `services.constraint-control`                      | `is_simulation: true`            | `is_simulation: false`, `use_sim_time: false`, real-time `cpuset` / `cpu_affinity` / `background_cpu_affinity`     |
| `services.semantic-perception`                     | `source_profile: 848x480x15`     | Match `cameras.yaml` (reference D455: `1280x720x15`) and set `cpuset` on non-isolated cores                        |
| Disarmed startup flags                             | Simulation auto-activates arm    | Keep `start_control_controllers: false`, `home_on_start: false`, and `prepare_on_start: false`                     |
| Table collision offset                             | Default simulated table          | Keep `table_collision_z_offset` equal in `robot-hardware` and `constraint-control` (`-0.058` for reference table)  |

### 3.3 Render, check preflight, and preview bring-up

Render with `--profile full` (the 11 release services other than `robot-viewer`), validate the
Compose file, run host preflight, and preview the startup order without starting containers:

```bash
python3 -m deployment.render.compose \
  --config "$REAL_SITE/site.yaml" \
  --output "$REAL_SITE/rendered" --profile full

docker compose -f "$REAL_SITE/rendered/compose.yaml" config --quiet
python3 -m deployment.operate.preflight --compose "$REAL_SITE/rendered/compose.yaml"
python3 -m deployment.operate.bringup --compose "$REAL_SITE/rendered/compose.yaml"
```

Choose a new `--output` directory for every render because `compose` refuses to overwrite an
existing directory.

<details>
<summary>Available Compose profiles and bringup options</summary>

Repeat `--profile` to combine capabilities. Each profile pulls in its dependencies:

| Profile            | Selects                                                                                          |
| ------------------ | ------------------------------------------------------------------------------------------------ |
| `full`             | The 11 release services except `robot-viewer`. Default for a physical robot.                     |
| `vla`              | Opt-in Pi0.5 policy and its camera, control, and orchestration dependencies (real or simulated). |
| `manipulation`     | `manipulation` and its dependencies                                                              |
| `visualization`    | `operator-ui` and its dependencies                                                               |
| `robot-viewer`     | Opt-in secondary RViz viewer. Nothing depends on it, and bring-up does not start it.             |
| `sim-manipulation` | Simulated manipulation stack without `policy-cameras`. Valid only with `hardware: simulated`.    |
| `simulation`       | Full simulated stack including `policy-cameras`. Valid only with `hardware: simulated`.          |

The `full` profile does not include VLA.
To add Pi0.5 VLA support, combine it with `--profile vla` and follow
[Pi0.5 VLA deployment](cli-and-runtime-reference.md#pi05-vla-deployment).

Options for `deployment.operate.bringup`:

| Option                          | Effect                                                               |
| ------------------------------- | -------------------------------------------------------------------- |
| `--execute`                     | Run read-only host preflight, then start the stages                  |
| `--confirm-exclusive-ownership` | Required with `--execute`. Confirms that previous owners are stopped |
| `--stage-timeout N`             | Timeout in seconds for each stage (default: `120`)                   |

Bring-up runs the stages listed in
[ordered bring-up stages](cli-and-runtime-reference.md#ordered-bring-up-single-entry-point) and
skips any stage absent from the rendered bundle.
Because `--wait` checks only container health and not ROS readiness, verify live frames,
calibration, ESDF fields, and controller states before enabling motion.

</details>

## Where to go next

- [AprilTag calibration targets](calibration-tags.md). Print or 3D-print table tags and verify
  their mounting poses.
- [Pre-cutover acceptance](pre-cutover.md). Run offline checks and package a frozen Release Bundle
  for production handover.
- [Real-hardware bring-up and cutover](real-hardware.md). Run the isolated display test, execute
  disarmed staged bring-up, verify readiness, and authorize bounded motion on the physical robot.
- [CLI and runtime reference](cli-and-runtime-reference.md). Look up simulated hardware mappings,
  GPU qualification probes, and container ROS 2 CLI helpers.
