# RPP documentation

Start with the track that matches your role. Every guide lists its own prerequisites and links to
related references.

## Getting started and architecture

| Guide | Contents |
| --- | --- |
| [Supported reference platform](getting-started/supported-platform.md) | Panther Lake hardware BOM, `6.17-rt` kernel, Vulkan GPU requirements, and support matrix |
| [System architecture overview](architecture/system-overview.md) | End-to-end perception, guardrails, control, orchestration pipeline, and runtime topologies |
| [Domain glossary](../GLOSSARY.md) | Canonical vocabulary across perception, simulation, guardrails, manipulation, and deployment |

## Operator and integrator (turnkey Sim & Real)

| Guide | Contents |
| --- | --- |
| [Simulated demo](testing/simulated-demo.md) | Turnkey single-host Docker simulated demo and RViz walkthrough |
| [Dual-machine simulated demo](testing/dual-machine-demo.md) | Split-host simulated demo (simulator on Machine A, stack on Machine B) |
| [Real-hardware deployment guide](deployment/README.md) | Single entry point for choosing a real-hardware deployment path |
| [Real-hardware bring-up and cutover](deployment/real-hardware.md) | Turnkey Docker Compose bring-up, supervised first run, readiness checks, recovery, and rollback |
| [Install and configure a site](deployment/new-site.md) | Create a site (the host configuration that renders the Docker Compose services for perception, action, and visualization) |
| [AprilTag calibration targets](deployment/calibration-tags.md) | Printable PDF, 3D-printable OBJ+MTL assets, mounting poses, and custom tag onboarding |
| [New host bring-up](deployment/new-host-bringup.md) | Initialize a fresh workstation and load prebuilt **Image Families** |
| [Pre-cutover acceptance](deployment/pre-cutover.md) | Offline automated acceptance, **Release Bundles**, and handover checklist |
| [CLI and runtime reference](deployment/cli-and-runtime-reference.md) | Complete CLI, image family, stage, VLA, and hardware probe reference |
| [Integration tests](testing/integration-tests.md) | Live automated simulation test suite covering guardrails, perception, manipulation, and VLA |

## Component and library consumer

| Guide | Contents |
| --- | --- |
| [Workspace layout and component catalog](development/workspace-layout.md) | Every first-party RPP component, standalone C++ and ROS 2 build commands, package docs, and directory layout |
| [ROS workspace](development/ros-workspace.md) | Install and build selected or all RPP packages in an Ubuntu 24.04 ROS 2 Jazzy workspace |
| [Dependencies](../DEPENDENCIES.md) | Aggregated external dependency versions and licenses |

## Developer and researcher

| Guide | Contents |
| --- | --- |
| [Developer guide](development/README.md) | Single entry point for choosing a workspace setup and development workflow |
| [Dev container](development/devcontainer.md) | VS Code dev container generated from `sites/sim-dev/site.yaml` |
| [ROS workspace](development/ros-workspace.md) | Native Ubuntu 24.04 + ROS 2 Jazzy workspace setup and build |
| [Environments and simulation](development/environments-and-simulation.md) | MuJoCo vs. PyBullet backends, SAPIEN viewer, and authoring **Cells**, **Tasks**, and **Environments** |
| [VLA policies](development/vla-policies.md) | Running and configuring Pi0.5 VLA (`fr3_vla`) with **Policy Execution Guardrails (PEG)** |
| [Host accelerators](development/host-accelerators.md) | Optional host-native OpenVINO, Intel iGPU, and Intel NPU driver setup |
| [Image transport](development/image-transport.md) | Shared-memory (`shm`), raw (`image`), and `compressed` (RVL depth) camera transport reference |
| [Contributing guide](../CONTRIBUTING.md) | Branching, coding guidelines, ament linters, and adding new components |

