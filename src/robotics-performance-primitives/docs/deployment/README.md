# Deployment on a physical robot

A deployment usually targets physical robot cells.
You can run the same site configuration against a simulated robot (`hardware: simulated`) for 
testing. For development workflows we recommend to follow the devcontainer or host installation
setups.

This section uses the [supported reference platform](../getting-started/supported-platform.md) as a
reference example for deploying RPP on a physical robot.
The reference cell uses an Intel Core Ultra Panther Lake host on Ubuntu 24.04 (`6.17-rt`), a Franka
FR3 or Panda arm with a UMI gripper, and five RealSense cameras.
If your cell uses other supported hardware, follow the same workflow and adapt the site files to
match your machine and rig.

Keep the physical emergency stop within reach whenever `robot-hardware` runs.
Never use `docker compose down` as an emergency stop.

## Deployment steps

Follow these steps in order to take a physical cell from hardware verification to supervised motion:

| Step | Guide                                                                    | What you do                                                                                                                                            |
| ---- | ------------------------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------ |
| 1    | [Supported reference platform](../getting-started/supported-platform.md) | Verify your workstation, `6.17-rt` kernel, robot arm, and cameras against the hardware baseline                                                        |
| 2    | [Install and configure](new-site.md)                                     | Create the host configuration that renders the Docker Compose services for perception, action, and visualization                                       |
| 3    | [AprilTag calibration targets](calibration-tags.md)                      | Print or 3D-print the reference table AprilTags and mount them flat on the worktable, or onboard custom tags                                           |
| 4    | [Pre-cutover acceptance](pre-cutover.md)                                 | Run offline acceptance checks and package a verified Release Bundle before a production handover (optional for lab bring-up)                           |
| 5    | [Real-hardware bring-up and cutover](real-hardware.md)                   | Test RViz display access, pass preflight, start disarmed, verify readiness, and authorize bounded motion                                               |

## Optional guides and reference

Use these guides when transferring images to another host, testing a site in simulation, enabling
optional features, or looking up commands:

- **Transfer prebuilt images to another host.** Follow [new host bring-up](new-host-bringup.md) to
  configure Docker, real-time limits, RealSense udev rules, and GUI credentials on another
  workstation and load prebuilt images copied from a reference host without source builds.
- **Test a site in simulation.** Before connecting a physical robot, validate your site with
  `hardware: simulated` using [simulated hardware](cli-and-runtime-reference.md#simulated-hardware)
  and the [simulated demo](../testing/simulated-demo.md).
- **CLI, profiles, VLA, and hardware probes.** Use the
  [CLI and runtime reference](cli-and-runtime-reference.md) for
  [ordered bring-up stages](cli-and-runtime-reference.md#ordered-bring-up-single-entry-point),
  [Pi0.5 VLA deployment](cli-and-runtime-reference.md#pi05-vla-deployment),
  [bounded GPU model tests](cli-and-runtime-reference.md#bounded-gpu-model-tests), the
  [RViz display test](cli-and-runtime-reference.md#rviz-display-test-no-robot-bringup), and
  [ROS 2 CLI inside containers](cli-and-runtime-reference.md#ros-2-cli-inside-containers).
- **Bare-metal development.** If you need native package builds on the host instead of containers,
  follow the [ROS workspace guide](../development/ros-workspace.md) and the
  [host accelerators guide](../development/host-accelerators.md).
