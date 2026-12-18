# Environments and simulation

This guide explains how developers and researchers configure physics engines, inspect scenes, and
author modular **Environments** in RPP without modifying the core simulator.

## Domain model

RPP separates physical simulation into five composable layers (see
[GLOSSARY.md](../../GLOSSARY.md)):

| Concept | Role | Reference package |
| --- | --- | --- |
| **Cell** | Fixed physical workspace: tables, enclosures, exterior camera mounts, AprilTags, and **Static Exclusion Geometry** | [pick_and_sort_cell](../../rpp/environments/pick_and_sort_cell/README.md) |
| **Robot Configuration** | Named robot arm, end effector, and on-robot sensors ready to spawn into a **Cell** | [panda_umi_description](../../rpp/robot-descriptions/robot-panda-umi/panda_umi_description/README.md) |
| **Task Props** | Reusable interactable objects, bins, fixtures, or boards placed in a **Cell** | [tabletop_manipulation](../../rpp/environments/tabletop_manipulation/README.md) |
| **Task** | Objective, reset randomization bounds, and scoring logic implementing `TaskInterface` | [rpp_env_core](../../rpp/environments/rpp_env_core/README.md) |
| **Environment** | Runnable composition of a **Cell**, **Robot Configuration**, **Task Props**, and optional **Task** | [rpp_pick_and_sort_environments](../../rpp/environments/rpp_pick_and_sort_environments/README.md) |

At runtime, the composed **Environment** resolves into a low-level **Scene** consumed by
`physics_sim` and `physics_sim_view`.

## Choosing a physics backend (MuJoCo vs. PyBullet)

`physics_sim` discovers physics backends through installed Python entry points
(`physics_sim_mujoco` and `physics_sim_pybullet`).
MuJoCo 4 is the default backend, and you can switch engines without changing any perception,
guardrail, or orchestration node:

- **Docker Compose site (`site.yaml`).** Set `sim_engine: mujoco` (default) or
  `sim_engine: pybullet` under `services.sim-scene.launch_arguments`, then re-render the Compose
  bundle.
- **Integration test runner.** Pass `--sim-engine mujoco` or `--sim-engine pybullet` to
  `scripts/rpp_integration_tests.py --target split`.
- **Standalone launch.** Pass `physics_engine:=pybullet` to
  `physics_sim/ros_physics_engine.launch.py`, or pass `sim_engine:=pybullet` to the
  `panda_umi_description` scene launch.

See [physics_sim_mujoco](../../rpp/experience/physics-simulation/physics_sim_mujoco/README.md)
and [physics_sim_pybullet](../../rpp/experience/physics-simulation/physics_sim_pybullet/README.md)
for engine-specific parameters, including optional MuJoCo cable elasticity.

## Rendering and viewer

`physics_sim_view` renders configured RGB-D cameras with SAPIEN 3's
Vulkan renderer, with `pyrender` available as a fallback.
Set `show_gui: true` under `services.sim-scene.launch_arguments` to open the interactive viewer
window alongside headless camera rendering.
For viewer navigation, spring forces, and overlay shortcuts, see
[the simulator viewer](../testing/simulated-demo.md#what-you-should-see).

## Authoring a new Task or Environment

1. **Define or reuse a Cell and Task Props:** Place static geometry and camera mounts in a
   **Cell** package and interactable objects in a **Task Props** package. Static obstacles are
   automatically forwarded to **Policy Execution Guardrails (PEG)** and excluded from TSDF/ESDF
   surface seeds via the colliders topic.
2. **Implement `TaskInterface`:** Subclass `TaskInterface` from `rpp_env_core` to define reset
   randomization (via `physics_sim` services) and step-by-step evaluation over
   `/physics_sim/simulation_state` and force/torque wrenches.
3. **Run with `rpp_task_runner`:** Pass your plugin spec (`task_plugin:=my_pkg.my_task:MyTask`)
   and JSON parameters (`task_params_json`) to `rpp_task_runner`, which exposes `/task/reset`,
   `/task/status`, and `/task/score`.
4. **Validate in the integration suite:** Add or run scenarios with
   [integration tests](../testing/integration-tests.md).
