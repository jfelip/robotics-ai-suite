{/* Copyright (C) 2026 Intel Corporation

SPDX-License-Identifier: Apache-2.0 */}

# Robotics Performance Primitives (RPP)

Robotics Performance Primitives (RPP) is a ROS 2 Jazzy stationary-arm manipulation stack for
vision-guided tabletop pick-and-sort and vision-language-action (VLA) policy execution. It uses
the same ROS 2 interfaces, container image families, and staged bring-up sequence across MuJoCo 4
with SAPIEN 3 simulation and physical Franka FR3 deployment.

Source code, component READMEs, and full operational guides live in
[`src/robotics-performance-primitives/`](https://github.com/open-edge-platform/robotics-ai-suite/tree/main/src/robotics-performance-primitives).

## Where to start

<Grid columns="2">

<GridCard title="Simulation reference" to="/development-stack/software_references/stationary_arm/rpp/simulation/">

Run the pick-and-sort tabletop manipulation demo in Docker with MuJoCo 4, SAPIEN 3, OpenVINO™
perception, 1 kHz Policy Execution Guardrails, and optional Pi0.5 VLA.

</GridCard>

<GridCard title="Physical hardware deployment" to="/development-stack/software_references/stationary_arm/rpp/deployment/">

Deploy RPP on an Intel® Core™ Ultra PREEMPT_RT host with a Franka FR3 arm, UMI gripper, and
multi-camera RealSense rig using Disarmed Start staged bring-up.

</GridCard>

</Grid>

## Architecture

The staged bring-up launches services in eight dependency-ordered stages across simulation or
physical hardware, calibration, perception, guardrails, orchestration, and the RViz operator panel.

```mermaid
flowchart LR
  subgraph A["Machine A: Simulation and cameras (Stage 1)"]
    PHYS["MuJoCo 4 Physics"] -->|scene poses| SAPIEN["SAPIEN 3 Cameras (4x pole + 1x wrist)"]
  end

  subgraph B["Machine B: Control, perception, and orchestration"]
    HW["Stage 2: robot-hardware (ros2_control)"]
    COLL["Stage 3: env-colliders"]
    CAL["Stage 4: online-calibration"]
    ESDF["Stage 5a: scene-geometry (TSDF / ESDF)"]
    SEM["Stage 5b: semantic-perception (YOLO26 OpenVINO)"]
    UI["Stage 6: operator-ui (RViz Manipulation Panel)"]
    PEG["Stage 7: constraint-control (1 kHz PEG)"]
    ORCH["Stage 8: Orchestration (manipulation, action-executor, mode-manager)"]

    CAL -->|/tf_static| ESDF
    CAL -->|/tf_static| SEM
    COLL -->|static colliders| PEG
    ESDF -->|/field/esdf| PEG
    SEM -->|semantic tracks| ORCH
    ORCH -->|twist cmd| PEG
    ORCH -->|gripper and mode switches| HW
    PEG -->|1 kHz vel| HW
    HW -->|joint_states, /tf, gripper| UI
    UI -->|control modes, pick/place| ORCH
  end

  PHYS -->|/clock, sim joints| HW
  PHYS -->|simulation_state| COLL
  SAPIEN -->|4x pole RGB| CAL
  SAPIEN -->|4x pole RGB-D| ESDF
  SAPIEN -->|4x pole RGB-D| SEM
  SAPIEN -->|5x RGB cameras| UI
```

Source: [assets/rpp-architecture.drawio](assets/rpp-architecture.drawio) ·
export: [assets/rpp-architecture.svg](assets/rpp-architecture.svg)

<details>

<summary>ASCII source</summary>

```text
+----------------------------------+        +----------------------------------------------------+
| Machine A (Stage 1: sim-scene)   |        | Machine B (Control, Perception & Orchestration)    |
|                                  |        |                                                    |
|  MuJoCo 4 Physics                |        |  Stage 4: online-calibration                       |
|   |-- scene poses --> SAPIEN 3   |------->|   |-- /tf_static --> Stage 5a: scene-geometry      |
|   |                   (4 pole +  |  RGB   |   |-- /tf_static --> Stage 5b: semantic-perception |
|   |                    1 wrist)  |  RGB-D |                                                    |
|   |                              |        |  Stage 3: env-colliders -- static colliders --+    |
|   |-- simulation_state --------->|------->|  Stage 5a: TSDF / ESDF --- /field/esdf ------+|    |
|   |                              |        |                                              vv    |
|   |-- /clock, sim joints ------->|------->|  Stage 2: robot-hardware <--- 1 kHz vel -- Stage 7 |
|                                  |        |    ^          |                            (PEG)   |
|  5x RGB cameras ---------------->|------->|    |   joint_states, /tf                     ^     |
+----------------------------------+        |    |          v                              |     |
                                            |    |   Stage 6: operator-ui (RViz)           |     |
                                            |    |          | modes, pick/place            |     |
                                            |    |          v                              |     |
                                            |    +-- Stage 8: Orchestration -- twist cmd --+     |
                                            |        (manipulation, action-executor,             |
                                            |         mode-manager) <--- semantic tracks (5b)    |
                                            +----------------------------------------------------+
```

</details>

### Core components

| Layer               | Component                                                                                       | Role                                                                                                          |
| ------------------- | ----------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------- |
| Simulation          | `physics_sim`, `physics_sim_mujoco`, `physics_sim_view`                                         | MuJoCo 4 physics (PyBullet optional) with SAPIEN 3 Vulkan RGB-D rendering and shared-memory transport         |
| Environments        | `pick_and_sort_cell`, `rpp_env_core`, `tabletop_manipulation`, `rpp_pick_and_sort_environments` | Modular tabletop cell, props, tasks, and composed environments                                                |
| Geometry perception | `tsdf_esdf_cpu`, `tsdf_esdf_ros`, `rpp_robot_geometry_mask`                                     | Confirmed multiview TSDF/ESDF reconstruction with robot self-filtering and static exclusion geometry          |
| Semantic perception | `semantic_vision_core`, `semantic_vision_ros`                                                   | OpenVINO™ YOLO26 semantic segmentation lifted through aligned depth into 3D object tracks                     |
| Online calibration  | `online_camera_calibration`                                                                     | AprilTag-based exterior camera pose refinement                                                                |
| Motion guardrails   | `policy_execution_guardrails` (PEG)                                                             | 1 kHz differential IK and Ruckig velocity shaping enforcing joint limits, self-collision, and ESDF clearance  |
| Manipulation        | `object_manipulation_primitives`, `action_chunk_executor`                                       | Pick-and-place state machine, mode orchestrator, action-chunk execution, and RViz operator panel              |
| Optional VLA        | `fr3_vla`                                                                                       | OpenVINO™ Pi0.5 VLA runtime and operator console routed through PEG                                           |
