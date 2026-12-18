# physics_sim_mujoco

MuJoCo 4 (`mujoco-core`) physics backend provider for the `physics_sim` ROS 2
contract (`physics_sim.providers` entry point `mujoco`).

## Purpose

`physics_sim_mujoco` implements `GenericPhysicsSimulation` using MuJoCo 4
`MjSpec` scene assembly, implicit-fast integration, elliptic contact cones,
native 6-axis force/torque sensors, and joint position, velocity (direct and
integrated-position), torque, and admittance effort control modes.

Rendering and interactive viewing remain handled by `physics_sim_view`
(`sapien` / `pyrender`) via `get_links_info()` and the viewer drag hooks
(`get_link_pose`, `get_link_subtree_mass`, `apply_external_force`).

## Usage

Select the MuJoCo backend via the `sim_engine` launch argument:

```bash
ros2 launch physics_sim ros_physics_engine.launch.py sim_engine:=mujoco
```

Or with the host simulator launcher:

```bash
./scripts/rpp_sim_host.sh --sim-engine mujoco
```

## Nodes, inputs, outputs, and parameters

This package provides a Python plugin loaded by `physics_sim`
(`physics_engine_node`). It does not define standalone ROS nodes or topics.

| Item        | Details                                                                   |
| ----------- | ------------------------------------------------------------------------- |
| Entry point | `physics_sim.providers: mujoco = physics_sim_mujoco.provider:PhysicsSimulationMujoco` |
| Sensors     | `6d_force_torque` (MuJoCo site `force` + `torque` sensors)                |
| Control     | `joint_pos`, `joint_vel` (`damping` / `integrated_position`), `joint_eff` (`torque` / `admittance`) |
| Dependency  | `mujoco-core==4.0.1`, `trimesh`, `pycollada`, `numpy>=1.26`               |

## Build and test

Inside the dev container:

```bash
colcon build --packages-select physics_sim physics_sim_mujoco
colcon test --packages-select physics_sim_mujoco
colcon test-result --verbose
```
