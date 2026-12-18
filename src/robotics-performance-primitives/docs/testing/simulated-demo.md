# Simulated demo

The simulated demo runs a tabletop pick-and-place cell in Docker without a physical robot or
physical cameras.
RViz opens on your desktop display with the **Manipulation** panel.

## Prerequisites

Verify that your host meets the
[simulation host requirements](../getting-started/supported-platform.md#simulation-host)
(Ubuntu 24.04 `x86_64`, Docker Engine and Compose v2, `git`, `git-lfs`, `vcstool`, a local X11
display, a Vulkan-ready GPU for SAPIEN rendering, and an Intel GPU for OpenVINO inference) and has
about 32 GB of free disk space for the container images and build cache.

On a multi-GPU host, run `ls -la /dev/dri/by-path/` and set `accelerators.gpu.device` in
`sites/sim-manipulation/site.yaml` to the Intel GPU render node.

## Set up the demo (Docker)

Clone only RPP from `robotics-ai-suite` using a partial sparse checkout and run the setup script:

```bash
git lfs install
git clone --filter=blob:none --sparse https://github.com/open-edge-platform/robotics-ai-suite.git ~/robotics-ai-suite
cd ~/robotics-ai-suite
git sparse-checkout set src/robotics-performance-primitives
cd src/robotics-performance-primitives
./scripts/rpp_setup.py
```

When prompted for the YOLO26 semantic model license, type `AGPL-3.0`, or pass
`--accept-model-license=AGPL-3.0` for non-interactive runs.
You can run `rpp_setup.py` again safely.
Existing site files, Xauthority copies, and models stay unchanged.

<details>
<summary>What rpp_setup.py does and available options</summary>

The `rpp_setup.py` script prepares the site without starting containers:

1. Imports the required third-party repositories into `rpp/third_party/` at their pinned revisions,
   and removes unused clean checkouts under `rpp/third_party/`.
   First-party components under `rpp/` stay tracked in Git and are never removed.
2. Creates `sites/sim-manipulation/site.yaml` from the template and fills in your host UID, GID,
   GPU and NPU device group IDs, and `$DISPLAY`.
3. Copies the loopback DDS profile and your desktop Xauthority into the site while keeping existing
   files intact.
4. Builds the image families with `deployment.build.build_all`.
   The first build takes time. Later runs reuse the Docker layer cache.
5. Generates the YOLO26 semantic models.
   Because these models use the AGPL-3.0 license, the script prompts you to type `AGPL-3.0` before
   it generates them.
6. Renders the Compose bundle and prints the bring-up plan and start command.

If a step fails, the script stops and prints the cause.

You can pass these optional flags to `rpp_setup.py`:

| Option                            | Effect                                                                      |
| --------------------------------- | --------------------------------------------------------------------------- |
| `--accept-model-license=AGPL-3.0` | Accept the YOLO26 model license without prompting, for non-interactive runs |
| `--keep-unused`                   | Keep checkouts under `rpp/third_party/` that the demo does not use          |

</details>

## Start the demo (Docker)

After setup completes, start the simulated demo:

```bash
./scripts/rpp_demo.py up
```

Check container states or stop the demo with the same script:

```bash
./scripts/rpp_demo.py status  # list container states
./scripts/rpp_demo.py down    # stop and remove demo containers
```

To run a different simulated site instead of the default `sim-manipulation`, pass `--site <name>`.

## What starts

`./scripts/rpp_demo.py up` starts the simulated manipulation stack in dependency order.
For the full pipeline diagram, see the
[system architecture overview](../architecture/system-overview.md).
For startup stages, simulated `robot-hardware` behavior, and enabling the optional Pi0.5 VLA
profile, see the
[CLI and runtime reference](../deployment/cli-and-runtime-reference.md#ordered-bring-up-single-entry-point).

The default `sim-manipulation` profile runs these ROS 2 nodes:

- **Simulation (`sim-scene`).** Physics simulation (`physics_sim` with MuJoCo 4 by default) and the
  SAPIEN RGB-D camera renderer (`physics_sim_view` and `rpp_render_publisher`).
- **Robot control interface (`robot-hardware`).** `ros2_control_node` with simulated arm and gripper
  controllers, `robot_state_publisher`, and `sim_gripper_bridge`.
- **Static colliders (`env-colliders`).** `env_to_colliders_node.py` publishing fixed table and cell
  obstacles.
- **Online calibration (`online-calibration`).** `online_camera_calibration_node` publishing camera
  extrinsic transforms from table AprilTags.
- **3D geometry (`scene-geometry`).** `tsdf_esdf_snapshot_provider`, `tsdf_esdf_field_stream`, and
  `rpp_robot_geometry_mask` building the live TSDF and ESDF obstacle field.
- **Semantic perception (`semantic-perception`).** `vision_infer_node` (YOLO26 on OpenVINO),
  `semantic_surflet_node`, and `multiview_semantic_surflet_fusion_node` publishing 3D object tracks.
- **Operator interface (`operator-ui`).** `rviz2` with the **Manipulation** panel, 3D scene view,
  and five camera feeds.
- **Policy Execution Guardrails (`constraint-control`).** `intel_peg_node` running 1 kHz
  differential inverse kinematics with collision and joint-limit guardrails.
- **Manipulation orchestration (`action-executor`, `mode-manager`, `manipulation`).**
  `action_chunk_executor_node`, `mode_orchestrator`, and `manipulation_coordinator`.

## What you should see

RViz opens the manipulation layout with the **Manipulation** panel on the left, the 3D view in the
center, and five rendered camera panels on the right.

![RViz window](images/rviz-window.png)

<details>
<summary>RViz layout details</summary>

- **Manipulation panel.** Shows the coordinator state (such as `State: IDLE`), control mode buttons,
  controller manager status, differential IK, velocity shaping, semantic vision, FastDense ESDF
  status, and end-effector wrench readings.
  It also provides object buttons (`apple`, `banana`, `bowl`, `cup`), placement areas (`blue`,
  `black`), a velocity slider, and grasp candidates.
  Velocity shaping stays inactive in this demo.
- **3D view.** Shows the robot model, the ESDF volume as magenta voxels, outlines and labels of
  detected objects, and arm and gripper frame axes.
- **Camera panels.** **Hand** shows the wrist D405 camera view.
  **Back Left**, **Back Right**, **Front Right**, and **Front Left** show the four pole cameras.

</details>

<details>
<summary>Optional: SAPIEN simulator viewer and controls</summary>

By default, the simulator runs headless (`show_gui: false`).
To open the SAPIEN Vulkan viewer window alongside RViz, set `show_gui: true` under
`services.sim-scene.launch_arguments` in `sites/sim-manipulation/site.yaml`, re-render the Compose
bundle, and restart the demo.

The viewer renders the same scene, lighting, and materials seen by the five simulated RGB-D cameras:
the Panda UMI arm with its blue fingertips and wrist D405 camera, the table with the apple, banana,
bowl, and cup, the blue and black placement bins, the AprilTag calibration markers, and the four
pole-mounted cameras.

![SAPIEN simulator viewer from the center](images/simulated-demo-view-centre.png)

Use these controls inside the simulator viewer:

- **Camera navigation.** Left drag to orbit, right or middle drag to pan, scroll to zoom, and press
  `F` to focus.
- **Interactive forces.** Hold `Ctrl` and left drag to pull bodies with a spring force, and press
  `Esc` to release.
- **Overlays.** Press `C` to toggle 3D camera frustums and live topic labels for all five cameras,
  press `W` to toggle contact force arrows and collision meshes, and press `Tab` to cycle a
  picture-in-picture camera preview in the bottom-right corner.

Viewer overlays appear only in the viewer window and never appear in published camera streams.

![SAPIEN simulator viewer with camera frustums, labels, and live preview](images/simulated-demo-view-overlays.png)

</details>

## Try the demo in RViz

Use the **Manipulation** panel on the left side of RViz to check system readiness and run
interactive pick-and-place tasks.
For scripted ROS 2 CLI commands inside containers, see
[ROS 2 CLI inside containers](../deployment/cli-and-runtime-reference.md#ros-2-cli-inside-containers).

### 1. Single pick and place

1. Under **Object**, click **cup** or any other enabled object (**apple**, **banana**, or **bowl**).
2. Click **Pick**.
   **Status** moves through `IDLE`, `PICKING`, and `HELD` as the arm reaches the object, closes the
   gripper, and lifts it.
3. Under **Placement area**, click **black** or **blue**.
4. Click **Place here**.
   **Status** changes to `PLACING`.
   The arm carries the object over the selected bin, releases it, and moves through `HOMING` back to
   `IDLE`.

The recording below shows this sequence with `cup` and the `black` placement area.

![Pick and place of the cup in the SAPIEN simulator](images/simulated-demo-pick-place.gif)

### 2. Automated table cleanup

Click **Clean up table** to run the multi-object cleanup sequence.
The coordinator picks each detected object on the table, places it in a bin, and returns home.
Click **Cancel** at any time to stop the sequence.

## Related guides

Use these guides for other simulated topologies, automated testing, and physical hardware:

- [Dual-machine simulated demo](dual-machine-demo.md). Split the simulator onto Machine A and the
  control, perception, and orchestration stack onto Machine B.
- [Run the simulated demo natively](../development/ros-workspace.md#6-run-the-simulated-demo-natively).
  Run the demo directly on Ubuntu 24.04 with ROS 2 Jazzy and `tmux` without Docker.
- [Integration tests](integration-tests.md). Run the automated live simulation test suite.
- [Pi0.5 VLA deployment](../deployment/cli-and-runtime-reference.md#pi05-vla-deployment). Enable
  vision-language-action policies in simulation from the **Run VLA** button in RViz.
- [Real-hardware deployment guide](../deployment/README.md). Move from simulation to a physical
  robot.
