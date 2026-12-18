# Panda UMI robot description

Robot description, launch files, MoveIt configuration and the Franka Hand adapter for the
Franka Emika Panda (FR3 arm) with the UMI gripper fingers, in the layout expected by
[`generic_robot_description`](../../infra/generic-robot-description).

![Panda UMI](robot_image.png)

## Packages

| Package | Purpose |
| --- | --- |
| `panda_umi_description` | URDF/Xacro model, controller and robot configs (the contract read by `generic_robot_description`), simulation and real-driver launch files, camera launch and helper nodes. |
| `panda_umi_moveit_config` | MoveIt 2 `move_group` configuration: SRDF, kinematics, joint limits, Pilz Cartesian limits and controller mapping. |
| `franka_continuous_gripper` | Hardware-only ROS 2 adapter for the Franka Hand: position, velocity and effort intents. See its [README](franka_continuous_gripper/README.md). |
| `franka_continuous_gripper_msgs` | Message definitions for the gripper adapter (`GripperState`). |

Licences and the version of every dependency are listed in [DEPENDENCIES.md](DEPENDENCIES.md).

## Requirements

- ROS 2 Jazzy on Ubuntu 24.04. The package versions used for verification are in
  [DEPENDENCIES.md](DEPENDENCIES.md).
- The RPP workspace packages that this description uses: `generic_robot_description`,
  `physics_sim` (simulation), `policy_execution_guardrails` (arm velocity controller),
  `rpp_camera_shm` (shared-memory camera streams), and the Franka ROS 2 packages
  (`franka_hardware`, `franka_msgs`, `franka_robot_state_broadcaster`,
  `franka_fr3_arm_controllers`, `franka_description`) plus `realsense2_description`
  (URDF/STL meshes from ROS 2 Jazzy).
- `libfranka` 0.19.0 or newer for `franka_continuous_gripper` (`find_package(Franka 0.19.0)`). The
  devcontainer builds and verifies it with 0.20.4.

The workspace repositories provide these. Build them with the RPP workspace tooling (see the
parent workspace documentation), then build this repository with colcon:

```bash
colcon build --base-paths <workspace>/rpp/robot-descriptions/robot-panda-umi \
  --packages-select franka_continuous_gripper_msgs panda_umi_description panda_umi_moveit_config
```

`panda_umi_description` generates the simulation and real-IK URDFs and the pole-camera URDFs at
build time (`urdf/panda_umi_sim.urdf`, `urdf/panda_umi_real_ik.urdf`,
`urdf/objects/pole_with_cam*.urdf`, and one `urdf/objects/pole_camera_<role>.urdf` per pole
camera role). Do not edit the generated files.

## Simulation

Simulation is split across two launch files so the physics simulator and rendered cameras can run
independently from `ros2_control` (matching a real Franka deployment where `ros2_control` runs on
the robot-control host):

1. **Simulated scene & cameras** (`sim_scene.launch.py`): runs PyBullet physics, SAPIEN Vulkan
   PBR cameras, optical TFs, and optional shared-memory camera bridges.
2. **Simulated `ros2_control` stack** (`sim_control.launch.py`): waits for `/clock` and
   `/physics_sim/panda_umi/arm/joint_states` via `wait_for_sim_ready.py`, then starts
   `robot_state_publisher`, `ros2_control_node` (`physics_sim/TopicBasedHardwareInterface`), and
   `sim_gripper_bridge.py`.

```bash
# Terminal 1 (or Machine A): physics and rendered cameras
ros2 launch panda_umi_description sim_scene.launch.py show_gui:=false

# Terminal 2 (or Machine B): simulated ros2_control, robot_state_publisher and gripper bridge
ros2 launch panda_umi_description sim_control.launch.py
```

`sim_scene.launch.py` arguments:

| Argument | Default | Meaning |
| --- | --- | --- |
| `scene` | `config/pick_and_sort_scene.yaml` | Simulation scene file. |
| `show_gui` | `false` | Open the simulator viewer: the render-engine window with orbit camera, Ctrl+drag forces, contacts and collision meshes (SAPIEN backend). |
| `debug_gui` | `false` | Open the physics engine's own window (PyBullet GUI). |
| `tf_prefix` | `panda_umi_` | TF and joint prefix of the robot. |
| `sim_engine` | `` | Physics engine. An empty value selects the default. |
| `cameras` | `back_yn,front_yn,back_yp,front_yp` | Camera roles bridged to shared memory. |

`sim_control.launch.py` arguments:

| Argument | Default | Meaning |
| --- | --- | --- |
| `tf_prefix` | `panda_umi_` | TF and joint prefix of the robot. |
| `sim_topic_prefix` | `physics_sim` | Topic prefix published by `physics_sim`. |
| `wait_timeout_sec` | `120.0` | Seconds `wait_for_sim_ready.py` waits for `/clock` and arm joint states. |
| `gripper_bridge_delay` | `15.0` | Seconds after `ros2_control` launch before starting `sim_gripper_bridge.py`. |
| `use_sim_time` | `true` | Follow the simulator `/clock`. |

Together, the two launch files publish the same interfaces as the real robot:

- from `sim_scene.launch.py`: `/<role>/color/image_raw` and `/<role>/aligned_depth_to_color/image_raw`
  with their `camera_info` topics (plus `/<role>/*/shm/*` or `/compressed` depending on transport),
  `/clock`, `/physics_sim/simulation_state`, `/physics_sim/panda_umi/{arm,gripper}/joint_states`,
  the F/T wrench, and each pole camera's fixed `<role>_link` to `<role>_color_optical_frame` TF;
- from `sim_control.launch.py`: `/panda_umi/controller_manager`, `/panda_umi/joint_states`,
  `/panda_umi/robot_description`, `/tf`, and the Franka gripper topics from `sim_gripper_bridge.py`.

The simulated physics robot body omits the poles (`sim_pole_bodies: "true"` in the simulation
`xacro_args` of `config/default_params.yaml`). `pick_and_sort_scene.yaml` places the four corner
poles as separate fixed bodies (`urdf/objects/pole_camera_<role>.urdf`, each topped with the
RealSense D455 mesh from `realsense2_description`) at the same poses so a test can move
one with `set_body_pose`. Meanwhile, `sim_control.launch.py` renders `/panda_umi/robot_description`
for `robot_state_publisher` with `sim_pole_bodies:=false` and `include_pole_camera_frames:=false`,
which keeps the four poles and D455 visuals visible in RViz under `panda_umi_pole_cam{1..4}_base_link`
without publishing ground-truth `<role>_link` or `<role>_color_optical_frame` TFs. As on the real
robot, online calibration remains the sole source of `<role>_link` transforms, while the real-IK
URDF (used by guardrails) and `robot_geometry_mask` keep the poles and their collision boxes.

`urdf/objects/block.urdf` is a 6 cm wooden block for scenes and tests that stack obstacles.

Simulated self-collision pairs come from `ADDITIONAL_ROBOT_DISABLE_COLLISIONS` in
`config/default_params.yaml`, prefixed with `tf_prefix` by `generic_robot_description`.

The simulated arm takes the joint impedance torques in the simulator's admittance mode
(`effort_command_mode: admittance` in the scene `custom_options`, see the `physics_sim`
README). Each torque drives a force-capped position motor, which keeps the light wrist
joints stable under the controller's delayed joint states. The simulated
`joint_impedance_controller` in `config/arm_controllers.yaml` therefore uses the real FR3
gains, effort limits and effort rate limits from `config/fr3_controllers.yaml`.

## Real robot

`robot_driver_real.launch.py` starts the Franka FR3 driver for the Panda UMI. It uses the
unmodified upstream Franka ROS 2 packages and the Franka Hand adapter. The robot stack calls it
through the `REAL_DRIVER` entry of the contract, with `use_upstream_franka` set to `true`.

```bash
ros2 launch panda_umi_description robot_driver_real.launch.py robot_ip:=<robot-ip>
```

| Argument | Default | Meaning |
| --- | --- | --- |
| `robot_ip` | `""` | Franka control unit address (required when `use_fake_hardware` is `false`). |
| `use_fake_hardware` | `false` | Use the mock hardware interface instead of the robot. |
| `start_gripper_node` | `true` | Start the `franka_continuous_gripper` adapter. |
| `table_collision_z_offset` | `-0.058` | Vertical offset in metres of the table collision mesh. |
| `start_robot_state_publisher` | `true` | Start `robot_state_publisher`. |
| `start_control_controllers` | `true` | Activate the control controllers after the driver starts. |
| `active_controller` | `arm_forward_velocity_controller` | Controller activated at start. |
| `load_controllers` | `arm_forward_velocity_controller` | Controllers loaded at start. |
| `ros2_control_cpu_affinity` | `` | CPU list for the ros2_control process. |

Unless `use_fake_hardware` is `true`, the driver also starts `hardware_recovery`, which exposes
Franka error recovery as a Trigger service.

## Cameras

`cameras.launch.py` compresses the wrist D405 and exterior camera streams used for
data recording and by the policy into resized PNG streams
(`/<role>/color/image_raw_c/compressed`) and bridges the D405 static transform. On real
hardware, `rpp_camera_capture` owns all USB RealSense cameras (including the wrist D405)
and publishes shared-memory frames consumed by `shm_image_compressor`.

It takes either a versioned deployment file (`deployment_config`, schema version 1) or the legacy
launch tunables. The deployment file is authoritative when it is given.

| Argument | Default | Meaning |
| --- | --- | --- |
| `deployment_config` | `` | Versioned deployment YAML. |
| `use_shm_compressor` | `true` | Compress the streams from shared memory with `shm_image_compressor`. |
| `use_wrist_shm` | `true` | Read wrist D405 frames from shared memory (`rpp_camera_capture`). Set `false` when a simulator publishes only `/d405/d405/color/image_raw`. |
| `output_width`, `output_height` | `320`, `180` | Resized image size. |
| `png_compression` | `3` | PNG compression level, 0 to 9. |
| `republish_exterior2`, `republish_exterior4` | `true` | Republish the `back_yn` and `back_yp` streams. |
| `d405_parent_frame` | `panda_umi_d405_link` | Parent frame of the D405 static transform. |
| `exterior_parent_frame` | `world` | Parent frame of the exterior camera transforms. |

## MoveIt

`panda_umi_moveit_config` provides `move_group` for the arm, with the planning group, named poses,
Pilz Cartesian limits and disabled collision pairs.

```bash
ros2 launch panda_umi_moveit_config move_group.launch.py
```

The launch expands `panda_umi.urdf.xacro` and `panda_umi.srdf` from this repository. It needs
the robot state and joint states from the driver or the simulator.

## Contract

`config/default_params.yaml` is the robot contract read by `generic_robot_description`. It
defines the description Xacro and its arguments, the simulation and real driver entry points, the
joint groups and controllers, the disabled collision pairs, the differential IK parameters and the
default simulation scene. Each entry is consumed by the generic launch files, so changing a name
or a topic here changes the whole stack.

The controllers are in `config/controller_manager.yaml`, `config/arm_controllers.yaml`,
`config/fr3_controllers.yaml` (real robot) and `config/gripper_controllers.yaml`.

## Layout

```
panda_umi_description/
  CMakeLists.txt, package.xml
  config/        robot contract, controllers, camera configs and simulation scenes
  launch/        sim_scene, robot_driver_real, robot_driver_sim, cameras
  scripts/       hardware_recovery, image compressors, simulator bridges
  urdf/          Panda UMI Xacro model, ros2_control and camera macros, object models
  meshes/        visual and collision meshes
panda_umi_moveit_config/
  config/        SRDF, kinematics, joint limits, Pilz limits, controller mapping
  launch/        move_group.launch.py
franka_continuous_gripper/       Franka Hand adapter (C++), see its README
franka_continuous_gripper_msgs/  GripperState message
panda_umi_demo.rviz              RViz layout used by the RPP workspace images
```

## Licence

Apache-2.0. See [LICENSE](LICENSE).
