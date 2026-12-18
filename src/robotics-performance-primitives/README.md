# Robotics Performance Primitives (RPP)

Building blocks for robot perception, control, collision-aware motion guardrails, physics
simulation, and manipulation. 

## Getting Started

Start with the path that matches your goal. Docker Compose is the primary turnkey path for
both simulation and physical hardware; native ROS 2 Jazzy workspace builds are supported for
bare-metal development and standalone component adoption.

| Goal                                                          | Start here                                                                     |
| ------------------------------------------------------------- | ------------------------------------------------------------------------------ |
| Run the simulated manipulation stack demo                     | Keep reading the guide below.                                                  |
| Run the RPP stack on reference or supported hardware          | [Real-hardware deployment guide](docs/deployment/README.md)                    |
| Build, debug, test, add Envs/Tasks, or run Pi0.5 VLA policies | [Developer guide](docs/development/README.md)                                  |
| Adopt components or ROS 2 packages in your own stack          | [Workspace layout and component catalog](docs/development/workspace-layout.md) |

### Turnkey simulated demo (Docker)

The simulated demo runs a tabletop pick-and-place cell in Docker without a physical robot or
physical cameras.
The table holds apples, bananas, cups, a bowl and two placement bins.
Use the **Manipulation** panel in RViz to pick an object and place it in a bin.

Clone only RPP from `robotics-ai-suite` using a partial sparse checkout, prepare the site and
images, and start the demo:

```bash
git lfs install
git clone --filter=blob:none --sparse https://github.com/open-edge-platform/robotics-ai-suite.git ~/robotics-ai-suite
cd ~/robotics-ai-suite
git sparse-checkout set src/robotics-performance-primitives
cd src/robotics-performance-primitives
./scripts/rpp_setup.py
./scripts/rpp_demo.py up
```

For prerequisites, viewer controls, and pick-and-place steps,
see the [simulated demo guide](docs/testing/simulated-demo.md).

![SAPIEN simulator viewer running the simulated demo](docs/testing/images/simulated-demo-view-centre.png)

![RViz manipulation layout for the simulated demo](docs/testing/images/rviz-window.png)

The demo combines seven technologies:

- **Simulation.** MuJoCo 4 simulates the Franka Panda arm, the continuous gripper, and the table
  objects, with PyBullet available as an alternate physics engine.
  SAPIEN Vulkan renderer generates 30 Hz RGB-D streams for four pole cameras and one wrist
  camera.
  The arm and gripper connect through `ros2_control` to match the interface on physical hardware.
- **Policy Execution Guardrails (PEG).** A 1 kHz differential inverse-kinematics layer converts
  twist commands into safe joint velocities. PEG enforces joint limits, self-collision avoidance, 
  static obstacle clearance, and live scene clearance before commands reach the arm controller.
- **Online camera calibration.** Multi-camera extrinsic calibration detects fixed AprilTag markers
  on the table and fuses their poses over a sliding window. If a camera moves during operation, 
  calibration detects the shift and updates the transform.
- **3D geometry and ESDF.** A CPU depth-fusion pipeline combines the four pole depth streams into
  a live Truncated Signed Distance Field (TSDF) and Euclidean Signed Distance Field (ESDF).
  It masks out the robot links and static table geometry so the distance field represents only dynamic
  or unmodeled obstacles in the workspace.
- **Semantic perception.** YOLO26 runs 2D instance segmentation on OpenVINO across the four pole
  cameras. Aligned depth projects each mask into 3D, and multi-view fusion tracks objects over time.
- **Manipulation and operator interface.** A pick-and-place state machine plans grasps from tracked
  objects and streams twist commands to PEG and the gripper controller.
  RViz displays the **Manipulation** panel, the 3D scene with the ESDF overlay, and all five
  camera feeds. Use the panel to check system readiness and run pick-and-place tasks.
- **VLA runtime.** An optional OpenVINO runtime runs Pi0.5 vision-language-action policies from
  the camera feeds, joint states, and gripper state.
  It filters policy joint velocities through PEG for collision avoidance before integrating them
  into joint targets.
  The runtime streams those targets to a 1 kHz joint impedance controller at a steady rate,
  decoupled from model inference latency.
  To run policies in simulation from the **Manipulation** panel, you need to provide a Pi0.5 model.
  See the [Pi0.5 VLA deployment instructions](docs/deployment/cli-and-runtime-reference.md#pi05-vla-deployment)
  for setup steps.

### Turnkey real-hardware stack (Docker)

Targets the [supported reference platform](docs/getting-started/supported-platform.md) (Intel
Core Ultra Panther Lake, Ubuntu 24.04 with `6.17-rt`, Franka FR3/Panda + UMI continuous gripper,
and 4+1 RealSense RGB-D cameras). **Staged Bring-up** always starts in **Disarmed Start** with
fresh sensor feedback and inactive arm controllers before an operator authorizes motion. Follow
the [real-hardware deployment guide](docs/deployment/README.md).

## Architecture and documentation

- [Documentation index](docs/README.md) — full guide index organized by persona and topic
- [System architecture overview](docs/architecture/system-overview.md) — end-to-end pipeline,
  interfaces, and single-host vs. dual-machine topologies
- [Domain glossary](GLOSSARY.md) — canonical RPP terminology across perception, simulation,
  guardrails, manipulation, and deployment
- [Integration tests](docs/testing/integration-tests.md) — automated live simulation suite
  covering guardrails, ESDF, calibration, semantic fusion, manipulation, and VLA
- [Contributing guide](CONTRIBUTING.md) — workflow, coding guidelines, linting, and adding
  components

## License

Copyright (c) 2026 Intel Corporation. Licensed under the Apache License, Version 2.0; see
[LICENSE](LICENSE).
