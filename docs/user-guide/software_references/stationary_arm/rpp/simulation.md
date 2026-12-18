{/* Copyright (C) 2026 Intel Corporation

SPDX-License-Identifier: Apache-2.0 */}

# RPP simulation reference

The simulated demo runs the full Robotics Performance Primitives (RPP) pick-and-sort tabletop
manipulation cell in Docker without a physical robot or physical cameras. MuJoCo 4 simulates the
Franka Panda arm, continuous UMI gripper, and tabletop props while SAPIEN 3 renders four calibrated
RGB-D cameras and a wrist camera.

## Prerequisites

* **OS and architecture**: Ubuntu 24.04 (`x86_64`) with Docker Engine (`containerd-snapshotter`)
  and Docker Compose v2.
* **GPU**: Intel® GPU (for OpenVINO™ semantic perception and optional Pi0.5 VLA inference) and a
  Vulkan-capable GPU for SAPIEN 3 camera rendering.
* **Disk space**: At least 35 GB free for the container images and build cache.
* **Tools**: `git`, `git-lfs`, `python3`, `python3-yaml`, and a desktop X11 session for RViz.

## Set up and run the simulated demo

### 1. Clone only RPP with a partial sparse checkout

Use a partial clone and sparse checkout so Git downloads only `src/robotics-performance-primitives/`
and its Git LFS assets instead of the full `robotics-ai-suite` repository:

```bash
git lfs install
git clone --filter=blob:none --sparse \
  https://github.com/open-edge-platform/robotics-ai-suite.git ~/robotics-ai-suite
cd ~/robotics-ai-suite
git sparse-checkout set src/robotics-performance-primitives
cd src/robotics-performance-primitives
```

### 2. Prepare the site, third-party repositories, and container images

```bash
./scripts/rpp_setup.py
```

`rpp_setup.py` imports the pinned external repositories (`franka_description`, `franka_ros2`),
renders the `sim-manipulation` site bundle and Compose file, builds the container image families,
and prompts before exporting optional AGPL-3.0 YOLO26 semantic models (pass
`--accept-model-license=AGPL-3.0` for non-interactive setup).

### 3. Start the demo

```bash
./scripts/rpp_demo.py up
```

`rpp_demo.py up` executes staged bring-up from Stage 1 (simulation and static colliders) through
Stage 8 (RViz operator UI).

### 4. Run a pick-and-place cycle

1. Confirm all stages are healthy with `./scripts/rpp_demo.py status`.
2. In the RViz **Manipulation** panel, verify live 3D object tracks and ESDF obstacle clearance.
3. Select a tabletop object (apple, banana, cup, or bowl) and a placement bin, then dispatch a
   pick-and-place command.
4. Stop all containers when finished:

```bash
./scripts/rpp_demo.py down
```

## Development and testing

* **Dev container**: Run `./scripts/rpp_setup.py --site sim-dev` to render
  `.devcontainer/rpp-sim-dev/devcontainer.json` for building and testing individual ROS 2 packages
  with `colcon`.
* **Native ROS 2 Jazzy workspace**: Partial-clone `robotics-ai-suite` directly into `~/ros2_ws`
  (`git sparse-checkout set src/robotics-performance-primitives`) and run
  `./scripts/rpp_host_install.sh` from `~/ros2_ws/src/robotics-performance-primitives`. See
  [`docs/development/ros-workspace.md`](https://github.com/open-edge-platform/robotics-ai-suite/blob/main/src/robotics-performance-primitives/docs/development/ros-workspace.md).
* **Unit and integration tests**: Run `python3 -m pytest deployment/tests tests/integration/unit`
  for host checks, or `scripts/rpp_integration_tests.py` for live perception, PEG, calibration,
  manipulation, and VLA tests.

## Next steps

* Proceed to [RPP physical hardware deployment](deployment.md) for Intel® Core™ Ultra `PREEMPT_RT`
  host setup, camera calibration, acceptance checks, and Franka FR3 cutover.
