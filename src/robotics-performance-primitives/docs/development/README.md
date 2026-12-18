# Develop with RPP

Use this guide to choose your development setup and find the right workflow for building,
debugging, testing, authoring simulation tasks, or running vision-language-action policies.

If you only want to run the turnkey simulated demo first, follow the
[simulated demo guide](../testing/simulated-demo.md).

## Choose your workspace setup

You can develop in a VS Code dev container or directly on an Ubuntu 24.04 host with ROS 2 Jazzy.
Pick one setup based on how you work:

| Setup                                     | Best for                                                                               | Start here                                  |
| ----------------------------------------- | -------------------------------------------------------------------------------------- | ------------------------------------------- |
| VS Code dev container                     | Reproducible full-stack builds, debugging, and running the live integration suite      | [Dev container](devcontainer.md)            |
| Native Ubuntu 24.04 ROS 2 Jazzy workspace | Bare-metal builds, single-package development, or extending an existing ROS workspace  | [ROS workspace](ros-workspace.md)           |

- **Dev container (recommended for full-stack work).** The container includes OpenVINO, Intel GPU
  and NPU user-space runtimes, `libfranka`, and ROS 2 build tools.
  Use this setup when you want an isolated environment that matches the release images.
- **Native ROS 2 Jazzy workspace.** Build RPP directly on your host with `colcon`, or pull in a
  single component as an overlay workspace.
  If you run OpenVINO on an Intel GPU or Intel NPU directly on the host, install the host drivers
  with [host accelerators](host-accelerators.md).

## Choose your development task

After your workspace builds, follow the guide for your task:

| Task                                                                             | Start here                                                    |
| -------------------------------------------------------------------------------- | ------------------------------------------------------------- |
| Run automated live simulation tests for perception, guardrails, and manipulation | [Integration tests](../testing/integration-tests.md)          |
| Switch between MuJoCo 4 and PyBullet or author Cells, Task Props, and Tasks      | [Environments and simulation](environments-and-simulation.md) |
| Run or integrate Pi0.5 vision-language-action policies with PEG                  | [VLA policies](vla-policies.md)                               |
| Submit code changes, follow style rules, and run `ament` linters                 | [Contributing guide](../../CONTRIBUTING.md)                   |

## Technical references

- [Workspace layout and component catalog](workspace-layout.md) explains the directory structure,
  first-party packages, standalone C++ core libraries, and third-party repository manifest.
- [Image transport](image-transport.md) documents `shm`, `image`, and `compressed` camera streams
  and topic contracts.
- [Domain glossary](../../GLOSSARY.md) defines canonical terms shared across perception, simulation,
  guardrails, manipulation, and deployment.
