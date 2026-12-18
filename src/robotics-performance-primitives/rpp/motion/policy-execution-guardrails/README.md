# Policy execution guardrails

Policy execution guardrails keep the velocity commands of a robot policy, a teleoperator
or a planner inside the safe envelope of the robot. The `intel_peg` differential IK node
turns Cartesian twist or joint velocity commands into joint velocities that respect the
joint position, velocity, acceleration and jerk limits and stay clear of self-collisions,
known obstacles and the scene signed distance field (ESDF). It solves a dense QP with
Eigen and filters the result with a control barrier function (CBF) built from FCL and
ESDF collision rows, at 1 kHz.

- Maintainer: Javier Felip Leon (javier.felip.leon@intel.com)
- License: Apache-2.0
- ROS 2 distribution: Jazzy (Ubuntu 24.04)

## Packages

| Package | Purpose |
| --- | --- |
| `policy_execution_guardrails` | The `intel_peg_node` IK node and its launch file, the `intel_peg` solver libraries, the `VelocityShapingController` ros2_control plugin, and the YAML obstacle feeder `collision_constraint_loader_node.py`. |
| `policy_execution_guardrails_msgs` | The obstacle services (`AddCollisionConstraint`, `RemoveCollisionConstraint`, `UpdateCollisionPose`) and the constraint influence messages. |

## Contents

| Path | Purpose |
| --- | --- |
| `policy_execution_guardrails/src/intel_peg_node.cpp`, `src/intel_peg_node/` | The IK node: parameters, inputs, control loop, obstacle services, diagnostics. |
| `policy_execution_guardrails/src/intel_peg/`, `include/policy_execution_guardrails/intel_peg/` | The solver libraries `intel_peg_core` (kinematics, dense QP, CBF filter, FCL and ESDF rows) and `intel_peg_urdf_model` (URDF chain and collision geometry). |
| `policy_execution_guardrails/src/velocity_shap*.cpp`, `include/policy_execution_guardrails/velocity_shap*.hpp` | The `velocity_shaper` library and the `VelocityShapingController` plugin. |
| `policy_execution_guardrails/scripts/` | The obstacle feeder nodes. |
| `policy_execution_guardrails/launch/intel_peg.launch.py` | Starts the IK node, and the obstacle loader when a file is given. |
| `policy_execution_guardrails/docs/INTEL_PEG_ARCHITECTURE.md` | Threads, data flow and timing of the IK node. |
| `policy_execution_guardrails_msgs/` | Message and service definitions. |
| `DEPENDENCIES.md` | Every dependency with its version and license. |

## The intel_peg solver

Each control tick reads the latest joint state and command, computes the task Jacobian,
solves the primary task (`peg_primary_solver`: `qp`, `dls` or `pinv`), and passes the
result through the CBF safety filter with the collision rows of the robot links against
themselves, the obstacles and the ESDF. Collision rows are expensive, so the solver
refreshes them on a schedule and reuses cached rows in between. The `method` parameter
selects the schedule:

| `method` | Collision row refresh |
| --- | --- |
| `intel_peg` (default) | The flagship flavor, the same as `intel_peg_dense_cached_rr`. |
| `intel_peg_dense_cached_rr` | Round robin: each tick refreshes a window of the obstacle and self-collision pairs, so every pair is refreshed once every `peg_collision_update_period` ticks; the other rows come from the cache. |
| `intel_peg_dense_cached` | Every pair is refreshed together once every `peg_collision_update_period` ticks; the rows are cached in between. |
| `intel_peg_dense` | Every pair is refreshed on every tick. |

`peg_collision_update_period` (default 33), `peg_collision_env_pair_budget`,
`peg_collision_self_pair_budget` and `peg_collision_max_row_age` tune the cached flavors.

## Requirements

- ROS 2 Jazzy on Ubuntu 24.04.
- System libraries: FCL (`libfcl-dev`), Assimp (`libassimp-dev`), nlohmann-json
  (`nlohmann-json3-dev`), Eigen 3 and `pkg-config`.
- ROS packages: `rclcpp`, `rclpy`, `ros2_control` (`controller_interface`,
  `hardware_interface`, `realtime_tools`), `pluginlib`, `ruckig`, `urdf`, `tf2_ros` and the
  standard message packages.
- RPP packages from other repositories: `tsdf_esdf_cpu` and `tsdf_esdf_msgs`
  (`perception/tsdf_easd_mc_cpu`, the ESDF input). Both live alongside this package
  in the RPP monorepo.

[DEPENDENCIES.md](DEPENDENCIES.md) lists every dependency with the version it was verified
with and its license.

## Build

Clone the repository into the `src` folder of a colcon workspace that also has the RPP
packages above, then build:

```bash
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to policy_execution_guardrails \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Build in Release: the IK node runs a 1 kHz loop.

### Use the solver as a library

The package exports the CMake targets `policy_execution_guardrails::intel_peg_core`,
`policy_execution_guardrails::intel_peg_urdf_model` and
`policy_execution_guardrails::velocity_shaper`, and finds their dependencies:

```cmake
find_package(policy_execution_guardrails REQUIRED)
target_link_libraries(my_app
  policy_execution_guardrails::intel_peg_urdf_model
  policy_execution_guardrails::intel_peg_core)
```

`BuildChainDescription()` reads the kinematic chain and the collision geometry from a URDF,
`KinematicChain` computes the forward kinematics and Jacobians,
`PrimitiveFclCollisionChecker` computes the collision rows, and `PegController::Solve()`
returns the safe joint velocity. None of them needs a ROS node.

## Run the IK node

```bash
ros2 launch policy_execution_guardrails intel_peg.launch.py \
  robot_urdf:=/path/to/robot.urdf base_frame:=base_link ee_frame:=tool0 \
  params_file:=/path/to/intel_peg.yaml
```

| Argument | Default | Meaning |
| --- | --- | --- |
| `name`, `namespace` | `intel_peg`, empty | Node name and namespace. |
| `params_file` | empty | YAML parameters file, applied first. |
| `robot_urdf`, `base_frame`, `ee_frame` | empty | The robot URDF and the controlled chain. Required, here or in the parameters file. |
| `method` | empty (node default `intel_peg`) | Solver flavor. |
| `cpu_affinity`, `background_cpu_affinity` | empty | CPU lists of the control-loop thread and of the other threads. |
| `use_sim_time` | `false` | Use the `/clock` topic. |
| `collision_constraints_file` | empty | YAML file of static obstacles, loaded at start by `collision_constraint_loader_node.py`. |

An empty argument leaves the parameter to the parameters file or to the node default. In
the RPP robot stacks, `generic_robot_description` starts the node with the parameters of
the robot contract (`robot_control.launch.py` and `robot_ik.launch.py`).

### Interfaces

| Interface | Default name | Type |
| --- | --- | --- |
| Joint state input | `joint_states` (`joint_state_topic`) | `sensor_msgs/JointState` |
| Twist command input | `~/twist_cmd` (`twist_input_topic`) | `geometry_msgs/TwistStamped` |
| Joint velocity command input | `~/joint_velocity_cmd` (`joint_velocity_input_topic`) | `std_msgs/Float64MultiArray` |
| ESDF input | `/field/esdf` (`esdf_volume_topic`) | `tsdf_esdf_msgs/EsdfProduct` |
| Joint velocity output | `~/joint_velocity_out` (`joint_vel_output_topic`) | `std_msgs/Float64MultiArray` |
| Active state | `~/state` (`state_topic`) | `std_msgs/Bool` |
| Enable the IK | `~/enable` (`activate_srv_name`) | `std_srvs/SetBool` |
| Enable the ESDF input | `~/esdf_enable` (`esdf_enable_service`) | `std_srvs/SetBool` |
| Obstacles | `~/add_collision`, `~/remove_collision`, `~/update_collision_pose` | `policy_execution_guardrails_msgs/srv/*` |
| Diagnostics | `runtime_diagnostics` | `diagnostic_msgs/DiagnosticArray` |
| Constraint influences | `constraint_influences` | `policy_execution_guardrails_msgs/ConstraintInfluenceArray` |
| Collision markers | `debug/marker_array` (`debug_marker_topic`) | `visualization_msgs/MarkerArray` |

The node starts active. `~/enable` with `false` stops the command output (it ramps the
velocity to zero over `deactivation_ramp_duration_sec`), and `true` resumes it, also after
repeated safety faults deactivate it. `input_mode` (`auto`, `twist` or `joint_velocity`)
selects the command input; in `auto` the node keeps the current input while its commands
are fresh, and otherwise takes the first fresh input in `auto_command_priority`. A command
older than `cmd_timeout` stops the robot.

### Parameters

The node prints its effective configuration at start, and `ros2 param dump` lists every
parameter with its value. The main groups:

| Group | Parameters |
| --- | --- |
| Robot | `robot_urdf`, `base_frame`, `ee_frame` |
| Rates and timeouts | `rate` (1000 Hz), `output_rate`, `cmd_timeout`, `joint_state_timeout`, `diagnostics_rate`, `debug_marker_rate` |
| Solver | `method`, `peg_primary_solver`, `peg_dls_damping`, `qp_null_space_weight`, `qp_regularisation`, `null_space_gain`, `joint_limit_gain`, `peg_qp_*`, `peg_safety_filter_enabled` |
| Joint limits | `joint_resting_positions`, `joint_limit_damping_range`, `joint_limit_damping_gain`, `joint_limit_hard_stop_margin`, `peg_max_joint_acceleration_limits`, `peg_max_joint_jerk_limits`, `peg_enable_*_limits` |
| Collisions | `enable_self_collision`, `enable_env_collision` (both `false` by default), `collision_*_distance`, `self_collision_*_distance`, `disabled_collision_pairs` (JSON list of link pairs), `collision_cbf_alpha`, `peg_cbf_*`, `collision_velocity_*`, `peg_collision_*` |
| ESDF | `enable_esdf_subscription`, `esdf_frame_id`, `esdf_stale_timeout_sec`, `esdf_require_mask_applied`, `esdf_min_persistence_generations`, `esdf_mesh_*`, `esdf_collision_excluded_links`, `peg_esdf_*` |
| Recovery | `max_consecutive_safety_errors`, `recovery_*`, `deactivation_zero_duration_sec`, `deactivation_ramp_duration_sec` |
| Threads | `cpu_affinity`, `background_cpu_affinity`, `control_thread_rt_priority` |
| Trace | `peg_trace_enabled`, `peg_trace_rate`, `peg_trace_queue_capacity` |

`src/intel_peg_node/node_parameters.cpp` declares every parameter with its default and
its validity check.

### Obstacles

`~/add_collision` takes a JSON object: `name`, `type` (`sphere`, `box`, `cylinder` or
`capsule`), `position`, optional `orientation` (`[qx, qy, qz, qw]`) and the dimensions
(`radius`, `half_extents`, `length`), in the `base_frame` of the node. An
obstacle with the same name replaces the previous one.

- `collision_constraint_loader_node.py` reads the `obstacles` list of a YAML file (the
  entries use the JSON fields above) and sends them to the `add_collision` services in
  `target_services`.
- For simulated scenes, `physics_sim` ships `simulation_to_colliders_node.py` to mirror
  static `physics_sim_interfaces/SimulationState` bodies onto the `~/add_collision` and
  `~/remove_collision` services of `target_services`.

## VelocityShapingController

`policy_execution_guardrails/VelocityShapingController` is a ros2_control controller that
follows the joint velocity targets on `~/commands` (`std_msgs/Float64MultiArray`) with
Ruckig, at the controller update rate, under the `max_velocity`, `max_acceleration` and
`max_jerk` limits of its `joints`. A target older than `command_timeout_sec` is replaced by
a stop. `~/enable` (`std_srvs/SetBool`) enables the motion, or stops it and waits up to
`stop_timeout_sec` for the joints to stop; `~/state` reports the motion state.

## Known limitations

- The IK uses only the disabled collision pairs it is given; it does not generate any.
- Obstacles are expressed in the `base_frame` of the node.
- Obstacles are primitives: spheres, boxes, cylinders and capsules.
- The simulation collider bridge registers static objects only.

## Developing

Follow the RPP coding guidelines: C++17 with the Google C++ style used in the sources,
PEP 8 with 100-column lines for Python, an SPDX header in every file, and cyclomatic
complexity at most 15 per function (checked with `lizard` and `radon`). Build with
`-Wall -Wextra -Wpedantic` and no warnings. The repository ships no tests; changes are
verified in the RPP workspace.

## License

Apache-2.0. See [LICENSE](LICENSE) and [NOTICE](NOTICE).
