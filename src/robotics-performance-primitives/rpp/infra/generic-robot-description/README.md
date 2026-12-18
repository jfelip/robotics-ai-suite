# Generic robot description

`generic_robot_description` is the robot-agnostic launch and configuration layer of
the RPP robot stack. It starts the simulated or real robot interface, the control
stack (controllers, differential IK and, when installed, MoveIt), and it generates
the URDF files that simulation needs. The package contains no robot. A robot
description package provides the robot, and this package runs it through the
*generic robot description contract*.

- Package: `generic_robot_description`, version 0.1.0, license Apache-2.0
- Target: ROS 2 Jazzy
- Maintainer: Javier Felip Leon (javier.felip.leon@intel.com)

## Contents

| Path                                             | Purpose                                                    |
|--------------------------------------------------|------------------------------------------------------------|
| `launch/robot_stack.launch.py`                   | Entry point: interface and control in one launch.          |
| `launch/environment.launch.py`                   | Composes a Cell, freely placed Robot(s), Task Props, Task. |
| `launch/robot_hw_interface.launch.py`            | Simulation or real driver, robot_state_publisher.          |
| `launch/robot_control.launch.py`                 | Controller manager, joint group controllers, IK, MoveIt.   |
| `launch/robot_ik.launch.py`                      | The IK nodes of a robot, without its controllers.          |
| `scripts/env_to_colliders_node.py`               | Simulator-free Cell/Environment static colliders for PEG.  |
| `launch/robot_driver_sim.launch.py`              | Simulation adapter: physics engine, scene, render engine.  |
| `launch/robot_driver_real.launch.py`             | Placeholder real driver adapter, see below.                |
| `launch/include/robot_joint_group.launch.py`     | Controllers and IK of one joint group.                     |
| `launch/include/generate_robot_descriptions.launch.py` | Writes the simulation URDF and its collision cache.  |
| `launch/include/contract_config.py`              | Reads and resolves the robot contract (shared helper).     |
| `launch/include/environment_config.py`           | Loads Environment manifests and composes physics Scenes.   |
| `launch/include/intel_peg_config.py`             | Maps the robot contract to the IK node parameters.         |
| `config/default_params.yaml`                     | Template robot contract to copy into a robot package.      |
| `config/default_sim_scene.yaml`                  | Template simulation scene.                                 |
| `config/fastdds_discovery_super_client.xml`      | FastDDS super client profile for the discovery server.     |
| `scripts/validate_contract_config.py`            | Validates a robot package against the contract.            |
| `scripts/convert_urdf.py`                        | Resolves URIs and converts meshes for PyBullet.            |
| `scripts/setup_discovery_server.sh`              | Starts a DDS discovery server; source it in each shell.    |
| `scripts/stop_discovery_server.sh`               | Stops the discovery server; source it in each shell.       |

## Using the package

As a ROS 2 package, clone it into the `src` folder of a colcon workspace and build it:

```bash
git clone <repository-url> ~/ros2_ws/src/generic_robot_description
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --packages-select generic_robot_description --symlink-install
source install/setup.bash
```

The package has no tests of its own. Lint runs through `colcon test`, which runs the
ament linters (flake8, pep257, xmllint and cmake-lint) when `BUILD_TESTING` is on.
The copyright linter is skipped; SPDX headers are checked in review.

## Dependencies

External dependencies and the revisions they are verified with:

| Dependency                              | Kind            | Version or pin                                           | Used by                              |
|-----------------------------------------|-----------------|----------------------------------------------------------|--------------------------------------|
| ROS 2 Jazzy                             | ROS distribution | `jazzy`                                                  | all                                  |
| `launch`, `launch_ros`, `ament_index_python` | ROS packages | Jazzy release                                          | all launch files                     |
| `controller_manager` (`ros2_control_node`, `spawner`) | ROS package | Jazzy release                            | robot_control, robot_joint_group     |
| `joint_trajectory_controller`, `position_controllers`, `velocity_controllers` | ROS packages | Jazzy release | controllers spawned per group |
| `robot_state_publisher`, `tf2_ros`, `xacro` | ROS packages | Jazzy release                                       | robot_hw_interface, robot_control    |
| `ros_gz_bridge`                         | ROS package     | Jazzy release, only for `SIMULATION.engine: gazebo`      | robot_driver_sim                     |
| `physics_sim`, `physics_sim_view`        | RPP packages    | `rpp/experience/physics-simulation` (monorepo)           | simulation (launched, not imported) |
| `policy_execution_guardrails`           | RPP package     | `rpp/motion/policy-execution-guardrails` (monorepo)      | IK node (`intel_peg.launch.py`), colliders |
| `numpy`                                 | Python          | 1.26.4 (ROS Jazzy ABI)                                   | convert_urdf                         |
| `trimesh`                               | Python          | 5.2.0                                                    | convert_urdf                         |
| `Pillow`                                | Python          | 13.0.0                                                   | convert_urdf                         |
| `pybullet`                              | Python          | 3.2.7                                                    | PyBullet engine of `physics_sim`     |
| `PyYAML`                                | Python          | ROS package `python3-yaml`                               | all                                  |
| `ros2` CLI                              | Tool            | Jazzy                                                    | convert_urdf (`ros2 pkg prefix`)     |
| `fastdds` CLI                           | Tool            | Jazzy                                                    | discovery server scripts             |
| `taskset`                               | Tool, optional  | util-linux                                               | CPU affinity launch arguments        |

The Python versions are the ones in `deployment/images/simulation-requirements.txt`
and `deployment/images/control.Dockerfile` of the RPP workspace. The ROS package
versions are the Jazzy release that those images install.

## Robot contract

A robot description package that works with this package provides:

```text
<robot>_description/
  config/default_params.yaml        contract (copy config/default_params.yaml)
  config/controller_manager.yaml    ros2_control manager, used in simulation
  config/<group>_controllers.yaml   controllers of each joint group
  config/default_sim_scene.yaml     scene named by SIMULATION.config
  launch/robot_driver_sim.launch.py simulated robot adapter
  launch/robot_driver_real.launch.py real robot adapter
  urdf/<xacro entry point>          robot description
```

The contract file is namespaced. The keys the launch files read are:

| Key                       | Required | Purpose                                                              |
|---------------------------|----------|----------------------------------------------------------------------|
| `ROBOT_TYPE`              | yes      | Names the URDF files, `<ROBOT_TYPE>.urdf` and `<ROBOT_TYPE>_sim.urdf`. |
| `ROBOT`                   | yes      | Identifier, default TF prefix and launch defaults.                   |
| `DESCRIPTION`             | yes      | Package and xacro entry point, with the xacro arguments.             |
| `SIMULATION`              | yes      | Prefix, scene, timestep, substeps, pause and physics engine.         |
| `SIM_DRIVER`, `REAL_DRIVER` | yes    | Package and launch file of each adapter, with its launch arguments.  |
| `ROBOT_JOINT_GROUPS`      | yes      | Joint groups with joints, controllers and the optional IK chain.     |
| `PLANNING`                | no       | MoveIt package, launch file and arguments.                           |
| `ROBOT_STATE_PUB_FREQ`    | yes      | robot_state_publisher rate in Hz.                                    |
| `CONTROL_LOOP_RATE`       | yes      | ros2_control loop rate in Hz.                                        |
| `IK_METHOD`, `IK_PUB_RATE`, `IK_CMD_TIMEOUT_SEC`, `IK_SHOW_STATS` | yes | Differential IK settings. |
| `ADDITIONAL_ROBOT_DISABLE_COLLISIONS`, `OVERRIDE_ROBOT_DISABLED_COLLISIONS` | no | Disabled collision pairs by link name. |
| Other `IK_*`, `COLLISION_*`, `SELF_COLLISION_*` | no | IK solver, limit and collision settings, see below. |
| `ESDF_*`                  | no       | Optional ESDF input of the IK.                                       |

Values can be conditional on a launch argument, for example
`{when: use_fake_hardware, true: "false", false: "true"}`. The `robot_description_file`
argument, the xacro arguments and the `launch_args` of the adapters are rendered from the
contract and passed through to the robot package. The retired flat keys
(`ROBOT_HW_LAUNCH_PKG`, `ROBOT_HW_LAUNCHFILE`, `SIM_CONFIG`, `SIM_ENGINE`, ...) are
rejected by the validator.

### Validate a robot package

```bash
ros2 run generic_robot_description validate_contract_config.py my_robot_description
```

Pass several packages to validate them in one call, or `--config-file <name>` for another
configuration file. The validator checks the schema, the xacro entry point, the scene, the
adapter launch files, `controller_manager.yaml` and the controller files of each group.
It does not check robot-specific semantics.

## Launch the robot

The entry point is `robot_stack.launch.py`. Set `is_simulation:=false` for the real robot.

```bash
ros2 launch generic_robot_description robot_stack.launch.py \
    robot_config_pkg:=my_robot_description \
    robot_config_file:=default_params.yaml \
    is_simulation:=true
```

| Argument                    | Default               | Meaning                                                  |
|-----------------------------|-----------------------|----------------------------------------------------------|
| `robot_config_pkg`          | required              | Package that holds the contract.                         |
| `robot_config_file`         | `default_params.yaml` | Contract file in the package config directory.           |
| `tf_prefix`                 | from `ROBOT.default_tf_prefix` | TF prefix override.                             |
| `is_simulation`             | from `ROBOT.default_is_simulation` | `true` for simulation, `false` for the real robot. |
| `show_gui`                  | from `ROBOT.default_show_gui` | Open the simulation viewer: the render-engine window with orbit camera, Ctrl+drag forces, contacts and collision meshes (SAPIEN backend). |
| `debug_gui`                 | from `ROBOT.default_debug_gui`, then `false` | Open the physics engine's own debug window (PyBullet GUI). |
| `use_fake_hardware`         | from `ROBOT.default_use_fake_hardware` | Fake hardware in the real driver.       |
| `start_control_controllers` | `true`                | Spawn the command controllers.                           |
| `force_regenerate`          | `false`               | Regenerate the simulation URDF files.                    |
| `sim_config`                | `SIMULATION.config`   | Scene file override.                                     |
| `sim_prefix`                | `SIMULATION.prefix`, then `physics_sim` | Simulation transport prefix. The argument wins over the config, and the config wins over the default. |

`robot_hw_interface.launch.py` and `robot_control.launch.py` can be launched on their own
with the same contract arguments. The control launch also takes `start_ik`, the IK CPU
affinity (`ik_cpu_affinity`, `ik_background_cpu_affinity`), the ESDF static transform and the robot description arguments that are declared in its file.

The environment variables `ROS_DISCOVERY_SERVER` and `FASTRTPS_DEFAULT_PROFILES_FILE` are
forwarded to every node that the launch files start.

### Nodes started

| Node or include                            | Started by                 | When                                              |
|--------------------------------------------|----------------------------|---------------------------------------------------|
| `ros2_control_node`                        | robot_control              | Simulation. Real robots run their own manager.    |
| `spawner` `joint_state_broadcaster`        | robot_control              | Simulation.                                       |
| `static_transform_publisher` (ESDF frame)  | robot_control              | `publish_esdf_static_tf` is true.                 |
| `spawner` for each group controller        | robot_joint_group          | Simulation, or real with `spawn_on_real` (after 3 s). |
| IK node `<robot_id>_<group>_peg` (`intel_peg.launch.py`) | robot_joint_group, robot_ik | Group has `base_link` and `end_effector_link`, and `start_ik` is true. |
| `simulation_to_colliders_node.py`, one per IK group | robot_hw_interface | Simulation. It feeds the static scene objects to the IK, in the group base frame. |
| `robot_state_publisher`                    | robot_hw_interface         | Simulation.                                       |
| Physics engine, body spawner, render engine | robot_driver_sim          | Simulation.                                       |
| Simulated robot driver (`SIM_DRIVER`)      | robot_hw_interface         | Simulation.                                       |
| Real robot driver (`REAL_DRIVER`)          | robot_hw_interface         | Real robot.                                       |
| MoveIt planning launch (`PLANNING`)        | robot_control              | The MoveIt package is installed.                  |

### Simulation and control on different machines

The simulation and the control can run on different machines. The simulation launch owns
the physics, the simulated driver and `robot_state_publisher`. The control launch owns
`ros2_control_node`, the controllers and IK.

On the simulation machine:

```bash
ros2 launch generic_robot_description robot_hw_interface.launch.py \
  robot_config_pkg:=my_robot_description is_simulation:=true \
  sim_start_control_manager:=false sim_start_controllers:=false
```

On the control machine, with the same contract and the same ROS domain and DDS discovery:

```bash
ros2 launch generic_robot_description robot_control.launch.py \
  robot_config_pkg:=my_robot_description is_simulation:=true
```

Both machines must run the same robot description package version and keep the same
`tf_prefix` and simulation prefix. Start the simulation first, then the control. The
simulation publishes `/<sim_prefix>/<robot_id>/<group>/joint_states`, and the control
publishes the matching command topics.

To use a discovery server, source the helper on every machine before the launch:

```bash
source $(ros2 pkg prefix generic_robot_description)/share/generic_robot_description/scripts/setup_discovery_server.sh
```

Stop it with `stop_discovery_server.sh` from the same folder.

### Differential IK

Each joint group with a `base_link` and an `end_effector_link` gets an intel_peg node
of `policy_execution_guardrails`, named `<robot_id>_<group>_peg`.
`launch/include/intel_peg_config.py` maps the contract to the node parameters, which
are set in three layers, each overriding the previous one:

1. The node defaults, with the ESDF input off (`ESDF_ENABLE_SUBSCRIPTION` turns it on).
2. The contract: `IK_METHOD` (`intel_peg`, the flagship and the same as
   `intel_peg_dense_cached_rr`, or `intel_peg_dense_cached` or `intel_peg_dense`), the rates
   and timeouts, and the optional keys listed in `CONTRACT_PARAMETERS` of that file. A key
   that is not set keeps the node default.
3. The launch: `robot_ik.launch.py` takes a `params_file` and the node parameter arguments
   it declares, such as the topics, the frames, the input mode and the CPU affinity.

The launch also derives the frames, joints and topics of the group:

| Parameter                   | Value                                                       |
|-----------------------------|-------------------------------------------------------------|
| `base_frame`, `ee_frame`     | The group base and end-effector links, with the TF prefix.   |
| `joint_state_topic`         | `/<robot_id>/joint_states`                                   |
| `twist_input_topic`         | `/<robot_id>/<group>/twist_cmd`                              |
| `joint_velocity_input_topic` | `/<robot_id>/<group>/joint_velocity_cmd`                    |
| `joint_vel_output_topic`    | `/<robot_id>/<group>_forward_velocity_controller/commands`   |
| `state_topic`               | `/<robot_id>/<group>_ik_state`                               |
| `activate_srv_name`         | `/<robot_id>/controller_manager/<group>_ik_enable`           |
| `esdf_enable_service`       | `/<robot_id>/<group>_ik_esdf_enable`                         |
| `robot_urdf`                | The group `robot_urdf`, by default `<ROBOT_TYPE>_sim.urdf`.  |

To run the IK in its own process, for example next to a real robot driver that owns
the controllers:

```bash
ros2 launch generic_robot_description robot_ik.launch.py \
    robot_config_pkg:=my_robot_description is_simulation:=false \
    cpu_affinity:=15 background_cpu_affinity:=4-11
```

`group` selects one joint group and `name` renames its node. `ik_urdf_xacro_args`
(`name:=value` pairs) renders the IK URDF from the robot xacro with these arguments over
the contract ones, for example a site-specific table height.

#### Launching with ESDF enabled

When `enable_esdf_subscription` is `true`, `intel_peg` reads the `tsdf_esdf_msgs/EsdfProduct`
volume directly to keep the arm clear of scene obstacles. The robot contract configures the ESDF
input through its `ESDF_*` keys, and `robot_ik.launch.py` overrides the subscription flag, volume
topic, and volume frame at launch.

To start the simulated `panda_umi` control stack with the ESDF volume in `workcell_volume` and a
static transform from `world` to `workcell_volume`, start the controllers without the IK node, then
start `robot_ik.launch.py` with ESDF enabled:

```bash
ros2 launch generic_robot_description robot_control.launch.py \
  robot_config_pkg:=panda_umi_description \
  tf_prefix:=panda_umi_ \
  is_simulation:=true \
  start_ik:=false \
  publish_esdf_static_tf:=true \
  esdf_static_tf_parent_frame:=world \
  esdf_static_tf_child_frame:=workcell_volume \
  esdf_static_tf_x:=0.62 \
  esdf_static_tf_y:=0.0 \
  esdf_static_tf_z:=-0.365 \
  esdf_static_tf_roll:=0.0 \
  esdf_static_tf_pitch:=0.0 \
  esdf_static_tf_yaw:=0.0

ros2 launch generic_robot_description robot_ik.launch.py \
  robot_config_pkg:=panda_umi_description \
  is_simulation:=true \
  enable_esdf_subscription:=true \
  esdf_volume_topic:=/field/esdf \
  esdf_frame_id:=workcell_volume
```

- `start_ik:=false` skips launching the IK node inside `robot_control.launch.py` so the second
  command can launch it with explicit ESDF arguments.
- `publish_esdf_static_tf:=true` starts `tf2_ros/static_transform_publisher` using the
  `esdf_static_tf_*` arguments.
- `enable_esdf_subscription:=true` subscribes the IK node to `esdf_volume_topic` in `esdf_frame_id`.
  Other ESDF parameters come from the `ESDF_*` keys in the robot contract.

## Generated files

- `urdf/<ROBOT_TYPE>.urdf` and `urdf/<ROBOT_TYPE>_sim.urdf` in the robot package share,
  written by xacro and by `convert_urdf.py` in simulation. `force_regenerate:=true`
  deletes and rebuilds them. Writing to the shared install tree keeps URDF iteration fast
  without requiring a `colcon build` on each edit; non-root container images must ensure
  those share directories are writable (see `deployment/images/control.Dockerfile`).
- The conversion cache in the temporary folder `urdf_conversion_cache`, keyed by URDF path and
  content. Converted meshes are written beside the URDF. When the robot package is read-only,
  they go to the `generic_robot_description` share.
- The disabled collision pairs in `pybullet_self_collision_cache`, one JSON file per simulation
  URDF, rewritten on every launch with the configured pairs only: `OVERRIDE_ROBOT_DISABLED_COLLISIONS`
  when it is not empty, otherwise `ADDITIONAL_ROBOT_DISABLE_COLLISIONS`. The physics engine reads
  this file. It computes its own pairs only when the file is missing, so it does not add pairs of
  its own when the launch has written this file.

## Real robot adapter

`launch/robot_driver_real.launch.py` is a placeholder. It declares the normalized adapter
arguments and logs a warning. A robot package replaces it with the launch file of its
hardware driver, which starts the ros2_control hardware interface and the controllers.

## Creating a robot description package

1. Create a package named `<robot>_description` with `ament_cmake`, and add `urdf/`,
   `meshes/` and `config/` folders.
2. Write the xacro entry point in `urdf/`. Use the frames of REP 103 and REP 120, a
   `<robot>_base_link` base link and a `<robot>_ee_link` end effector. Use the `ros2_control`
   tags for the real and simulated hardware, selected with the `ros2_control_real` argument.
3. Copy `config/default_params.yaml`, `config/default_sim_scene.yaml` and write the
   controller files. Replace every `TODO` in the copied contract.
4. Write `launch/robot_driver_sim.launch.py` and `launch/robot_driver_real.launch.py` for the
   robot. The adapters receive `robot_ns`, `tf_prefix` and `robot_description_file`.
5. Validate with `validate_contract_config.py` and launch with `robot_stack.launch.py`.

Inspect the generated URDF with `ros2 run xacro xacro <robot>_description/urdf/<robot>.urdf.xacro`.

## Known limitations

- The IK uses only the configured disabled collision pairs; it does not generate any.
- The real robot adapter in this package is a placeholder.
- The package has no unit tests. The contract is checked by the validator.

## Developing

Follow the RPP coding guidelines of the workspace: PEP 8 with 99-column lines, Google
docstrings, type hints on function signatures, and an SPDX header in every source file.
Keep the launch arguments and the contract keys in sync with this README.

## License

Apache License 2.0. See [LICENSE](LICENSE).
