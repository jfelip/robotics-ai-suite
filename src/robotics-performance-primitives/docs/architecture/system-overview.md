# System architecture overview

Robotics Performance Primitives (RPP) is a ROS 2 Jazzy stack for robot perception, collision-aware
motion control, physics simulation, and manipulation.
The same calibration, 3D geometry, semantic perception, guardrail, and orchestration layers run in
simulation and on physical hardware.
Switching between simulation and a physical robot swaps only the sensor and robot boundary.

## End-to-end pipeline

![RPP bring-up stages and component interactions](../testing/images/simulated-demo-architecture.png)

*Editable diagram source: [simulated-demo-architecture.drawio](../testing/images/simulated-demo-architecture.drawio).*

Data flows through six layers:

| Layer                     | Role                                                                                                                                            |
| ------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------- |
| Sensor and robot boundary | Supplies RGB-D streams, joint states, and `ros2_control` interfaces from RealSense and Franka FCI on hardware, or MuJoCo 4 and SAPIEN in sim    |
| Online calibration        | Tracks fixed table AprilTags in the exterior RGB streams and publishes calibrated camera transforms on `/tf_static`                             |
| 3D geometry and vision    | Fuses depth into a live robot-masked TSDF and ESDF obstacle field, and lifts multi-view OpenVINO YOLO26 masks into 3D object tracks             |
| Guardrails and control    | Runs Policy Execution Guardrails (PEG) at 1 kHz to enforce joint limits, self-collision, static obstacles, and live ESDF clearance              |
| Orchestration and VLA     | Manages control modes, plans pick-and-place actions, streams action chunks, and optionally runs OpenVINO Pi0.5 VLA policies through PEG         |
| Operator interface        | Displays the RViz **Manipulation** panel, the 3D scene and ESDF overlay, and the five live camera feeds                                         |


## Runtime topologies

One codebase supports three containerized runtime topologies:

| Topology                  | Use case                                       | Hardware boundary                                                      | Camera transport | Start here                                                                                                      |
| ------------------------- | ---------------------------------------------- | ---------------------------------------------------------------------- | ---------------- | --------------------------------------------------------------------------------------------------------------- |
| Single-host simulated     | Local evaluation, interactive testing, and CI  | Simulator and simulated `ros2_control` on one Intel GPU host           | `shm`            | [Simulated demo](../testing/simulated-demo.md)                                                                  |
| Single-host real hardware | Deployment on a physical robot cell            | RealSense USB capture and Franka FCI `ros2_control` on one RT host     | `shm`            | [Deployment on a physical robot](../deployment/README.md)                                                       |
| Dual-machine split (Sim)  | Hardware-in-the-loop benchmarking and testing  | Simulator on a Vulkan GPU host, stack on an Intel GPU control host     | `compressed`     | [Dual-machine demo](../testing/dual-machine-demo.md) · [Integration tests](../testing/integration-tests.md)     |

You can also build and run the same packages directly in a native Ubuntu 24.04 ROS 2 Jazzy
workspace or inside the VS Code dev container for development.
See the [developer guide](../development/README.md).
