# Workspace layout and component catalog

This reference describes how Robotics Performance Primitives (`src/robotics-performance-primitives/`
inside `open-edge-platform/robotics-ai-suite`) is organized: its first-party component domains,
standalone C++ and ROS 2 build options, third-party manifest, and host and dev-container directory
layouts.

Every first-party RPP component lives under `rpp/<domain>/<component>` and can be adopted as part
of the full stack or independently in your own C++ or ROS 2 workspace.

## Component domains

| Domain                    | Scope                                                                            |
| ------------------------- | -------------------------------------------------------------------------------- |
| `rpp/environments/`       | Reusable **Cells**, **Task Props**, **Tasks**, and **Environments**              |
| `rpp/experience/`         | Simulation (`physics-simulation`) and render publisher                           |
| `rpp/infra/`              | Shared infrastructure (`camera-shm`, `generic-robot-description`, `tf-utils`)    |
| `rpp/motion/`             | Control, planning, guardrails, manipulation, and VLA controllers                 |
| `rpp/perception/`         | World model pipeline, calibration, geometry mask, TSDF and ESDF, and USB capture |
| `rpp/robot-descriptions/` | Per-robot URDF, gripper, and MoveIt configurations                               |
| `rpp/third_party/`        | External upstream ROS 2 packages imported with `vcstool` (git-ignored)           |


## Component catalog

### Perception (`rpp/perception/`)

| Component                   | Packages                                                            | Standalone core                                   | Purpose                                                                                                             | Docs                                                                                                                                                                                              |
| --------------------------- | ------------------------------------------------------------------- | ------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `tsdf_easd_mc_cpu`          | `tsdf_esdf_cpu`, `tsdf_esdf_msgs`, `tsdf_esdf_ros`                  | Yes (`tsdf_esdf_cpu`, C++11 CMake)                | Multi-camera CPU TSDF, ESDF, and Marching Cubes reconstruction with process-isolated ROS 2 pipeline                 | [README](../../rpp/perception/tsdf_easd_mc_cpu/README.md) · [Deps](../../rpp/perception/tsdf_easd_mc_cpu/DEPENDENCIES.md)                                                                         |
| `semantic-vision`           | `semantic_vision_core`, `semantic_vision_msgs`, `semantic_vision_ros` | Yes (`semantic_vision_core`, C++17 + OpenVINO)  | Multi-view 2D segmentation (YOLO26) lifted to 3D **Semantic Surflets** and temporally fused **Object Tracks**       | [README](../../rpp/perception/semantic-vision/README.md) · [Deps](../../rpp/perception/semantic-vision/DEPENDENCIES.md)                                                                           |
| `robot-geometry-filter`     | `rpp_robot_geometry_mask`, `robot_geometry_mask_msgs`               | ROS 2 package (C++)                               | Generates grid-aligned **Robot Geometry Masks** excluding articulated robot links and **Static Exclusion Geometry** | [README](../../rpp/perception/robot-geometry-filter/README.md) · [Deps](../../rpp/perception/robot-geometry-filter/DEPENDENCIES.md)                                                               |
| `online-camera-calibration` | `online_camera_calibration`                                         | ROS 2 package                                     | Continuous multi-camera AprilTag extrinsic calibration publishing `<role>_link` transforms on `/tf_static`          | [README](../../rpp/perception/online-camera-calibration/README.md) · [Architecture](../../rpp/perception/online-camera-calibration/docs/ARCHITECTURE.md) · [Deps](../../rpp/perception/online-camera-calibration/DEPENDENCIES.md) |
| `rpp-camera-capture`        | `rpp_camera_capture`                                                | ROS 2 package (C++)                               | Multi-camera USB RealSense capture publishing RGB-D frames over zero-copy shared memory (`rpp_camera_shm`)          | [README](../../rpp/perception/rpp-camera-capture/README.md) · [Deps](../../rpp/perception/rpp-camera-capture/DEPENDENCIES.md)                                                                     |

### Motion, guardrails, and manipulation (`rpp/motion/`)

| Component                        | Packages                                                               | Standalone core                                        | Purpose                                                                                                                               | Docs                                                                                                                                                                                                                                    |
| -------------------------------- | ---------------------------------------------------------------------- | ------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `policy-execution-guardrails`    | `policy_execution_guardrails`, `policy_execution_guardrails_msgs`      | ROS 2 package (C++ and `intel_peg_core` target)        | 1 kHz differential IK and velocity shaping enforcing ESDF obstacles, static colliders, self-collision, and joint limits               | [README](../../rpp/motion/policy-execution-guardrails/README.md) · [Architecture](../../rpp/motion/policy-execution-guardrails/policy_execution_guardrails/docs/INTEL_PEG_ARCHITECTURE.md) · [Deps](../../rpp/motion/policy-execution-guardrails/DEPENDENCIES.md) |
| `action_chunk_execution`         | `action_chunk_executor`                                                | ROS 2 package (Python)                                 | Streams time-indexed **Action Chunks** to PEG and gripper controllers with cancellation, timeout, and fault handling                  | [README](../../rpp/motion/action_chunk_execution/README.md) · [Deps](../../rpp/motion/action_chunk_execution/DEPENDENCIES.md)                                                                                                           |
| `object-manipulation-primitives` | `object_manipulation_primitives`, `object_manipulation_primitives_rviz` | ROS 2 packages (Python and C++ RViz plugin)           | **Manipulation Coordinator**, grasp planner, **Control Mode** orchestrator, and RViz **Manipulation** operator panel                  | [README](../../rpp/motion/object-manipulation-primitives/README.md) · [Deps](../../rpp/motion/object-manipulation-primitives/DEPENDENCIES.md)                                                                                           |
| `fr3-vla`                        | `fr3_vla`, `franka_fr3_arm_controllers`                                | ROS 2 packages (Python and C++ `ros2_control` plugin)  | Pi0.5 vision-language-action leader runtime (`pi05_leader_runtime`) and `JointImpedanceController` for Franka FR3                     | [README](../../rpp/motion/fr3-vla/README.md) · [Deps](../../rpp/motion/fr3-vla/DEPENDENCIES.md)                                                                                                                                         |

### Simulation and environments (`rpp/experience/`, `rpp/environments/`)

| Component                 | Packages                                                                                           | Standalone core                | Purpose                                                                                                                          | Docs                                                                                                                                      |
| ------------------------- | -------------------------------------------------------------------------------------------------- | ------------------------------ | -------------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------- |
| `physics-simulation`      | `physics_sim`, `physics_sim_interfaces`, `physics_sim_mujoco`, `physics_sim_pybullet`, `physics_sim_view` | ROS 2 packages (Python and C++) | Pluggable physics backends (MuJoCo 4 and PyBullet), `ros2_control` topic hardware interface, and SAPIEN Vulkan PBR viewer        | [README](../../rpp/experience/physics-simulation/README.md) · [Deps](../../rpp/experience/physics-simulation/DEPENDENCIES.md)             |
| `render-publisher`        | `rpp_render_publisher`                                                                             | ROS 2 package (C++)            | Native high-throughput RGB-D image publisher supporting `shm`, raw `image`, and `compressed` (including RVL depth)               | [README](../../rpp/experience/render-publisher/rpp_render_publisher/README.md)                                                            |
| `rpp_env_core`                   | `rpp_env_core`                                                                                     | ROS 2 package (Python)         | Core `TaskInterface` plugin API and `rpp_task_runner` node for modular **Environments**                                          | [README](../../rpp/environments/rpp_env_core/README.md)                                                                                   |
| `pick_and_sort_cell`             | `pick_and_sort_cell`                                                                               | ROS 2 package                  | Reference **Cell** assets and static collision layout for tabletop manipulation                                                  | [README](../../rpp/environments/pick_and_sort_cell/README.md)                                                                             |
| `tabletop_manipulation`          | `tabletop_manipulation`                                                                            | ROS 2 package                  | Reusable **Task Props** and tabletop pick-and-place **Tasks**                                                                    | [README](../../rpp/environments/tabletop_manipulation/README.md)                                                                          |
| `rpp_pick_and_sort_environments` | `rpp_pick_and_sort_environments`                                                                   | ROS 2 package                  | Composed runnable **Environments** combining `pick_and_sort_cell`, **Robot Configurations**, and **Tasks**                       | [README](../../rpp/environments/rpp_pick_and_sort_environments/README.md)                                                                 |

### Infrastructure and robot descriptions (`rpp/infra/`, `rpp/robot-descriptions/`)

| Component                   | Packages                                                                                             | Standalone core                         | Purpose                                                                                                            | Docs                                                                                                                                             |
| --------------------------- | ---------------------------------------------------------------------------------------------------- | --------------------------------------- | ------------------------------------------------------------------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------ |
| `camera-shm`                | `rpp_camera_msgs`, `rpp_camera_shm`                                                                  | ROS 2 packages (C++)                    | Zero-copy `memfd` and `SCM_RIGHTS` shared-memory image transport for local high-rate RGB-D streams                 | [msgs](../../rpp/infra/camera-shm/rpp_camera_msgs/README.md) · [shm](../../rpp/infra/camera-shm/rpp_camera_shm/README.md)                        |
| `generic-robot-description` | `generic_robot_description`                                                                          | ROS 2 package                           | Robot-agnostic description generation, URDF and mesh utilities, and shared IK and hardware launch templates        | [README](../../rpp/infra/generic-robot-description/README.md) · [Deps](../../rpp/infra/generic-robot-description/DEPENDENCIES.md)                |
| `tf-utils`                  | `tf_utils`                                                                                           | ROS 2 package                           | Shared TF2 lookup, framing, and transform utilities                                                                | [README](../../rpp/infra/tf-utils/README.md) · [Deps](../../rpp/infra/tf-utils/DEPENDENCIES.md)                                                  |
| `robot-panda-umi`           | `panda_umi_description`, `franka_continuous_gripper`, `franka_continuous_gripper_msgs`, `panda_umi_moveit_config` | ROS 2 packages (C++ and URDF/launch) | Franka Panda and FR3 plus UMI continuous gripper description, real and simulated launches, and VLA camera adapters | [README](../../rpp/robot-descriptions/robot-panda-umi/README.md) · [Deps](../../rpp/robot-descriptions/robot-panda-umi/DEPENDENCIES.md)          |

## External third-party manifest

See [DEPENDENCIES.md](../../DEPENDENCIES.md) and [NOTICE](../../NOTICE) for aggregated dependency
versions and third-party attributions.

## Host layout

Directory tree after a partial clone into `~/robotics-ai-suite` and running `./scripts/rpp_setup.py`:

```text
~/robotics-ai-suite/src/robotics-performance-primitives/
├── .devcontainer/                     # generated by rpp_setup.py from the site file (git-ignored)
├── deployment/                        # release tooling, site templates, and runbooks
├── docs/                              # workspace guides (start at docs/README.md)
├── scripts/                           # setup, host install, validation, and integration runners
├── sites/                             # per-site site.yaml, bundle/, models/, rendered/ (git-ignored)
├── tests/                             # live integration test suite
├── rpp/                               # first-party RPP components (tracked in git)
│   ├── environments/                  # pick_and_sort_cell, rpp_env_core, rpp_pick_and_sort_environments, tabletop_manipulation
│   ├── experience/
│   │   ├── physics-simulation/
│   │   └── render-publisher/          # rpp_render_publisher
│   ├── infra/
│   │   ├── camera-shm/                # rpp_camera_msgs, rpp_camera_shm
│   │   ├── generic-robot-description/
│   │   └── tf-utils/
│   ├── motion/
│   │   ├── action_chunk_execution/
│   │   ├── fr3-vla/
│   │   ├── object-manipulation-primitives/
│   │   └── policy-execution-guardrails/
│   ├── perception/
│   │   ├── online-camera-calibration/
│   │   ├── robot-geometry-filter/
│   │   ├── rpp-camera-capture/
│   │   ├── semantic-vision/
│   │   └── tsdf_easd_mc_cpu/
│   ├── robot-descriptions/
│   │   └── robot-panda-umi/
│   └── third_party/                   # external upstream checkouts (git-ignored, populated by vcs import)
├── CONTRIBUTING.md                    # workflow, coding guidelines, linting, and adding components
├── DEPENDENCIES.md                    # aggregated external dependency versions and licenses
├── LICENSE                            # Apache-2.0
├── NOTICE                             # aggregated third-party attributions
├── README.md                          # start here
├── .gitattributes                     # unified Git LFS rules for meshes, textures, packages, and assets
└── .gitignore                         # tracks rpp/*; ignores rpp/third_party/, sites/, and build/
```

## Inside the dev container

The dev container mounts the host clone into the ROS 2 workspace `src/` directory so `colcon`
discovers all packages under `rpp/` automatically:

```text
~/rpp-ws/                              # colcon workspace root
├── src/                               # bind-mount of host repository checkout
│   ├── rpp/                           # first-party components and rpp/third_party/
│   └── .devcontainer/ scripts/ ...    # workspace tooling and deployment files
├── build/                             # colcon build output (container-local volume)
├── install/                           # colcon install output (container-local volume)
└── log/                               # colcon log output (container-local volume)
```
