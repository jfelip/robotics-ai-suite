<!-- Copyright (C) 2026 Intel Corporation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Object manipulation primitives

ROS 2 (Jazzy) packages that pick and place known objects. A catalog describes each object
by its bounding box and its object-relative grasps. The manipulation coordinator matches
the tracks of the multiview semantic tracker to the catalog, ranks the reachable grasps,
and runs tick-driven pick and place primitives that command the arm and the gripper through
the action-chunk executor (`action_chunk_executor`, RPP `action_chunk_execution` repository).
The mode orchestrator switches the arm between joint velocity and joint impedance control,
with the IK ESDF constraint and semantic processing set to match. An RViz touch panel drives
both nodes.

| Package | Purpose |
| ------- | ------- |
| [`object_manipulation_primitives`](object-manipulation-primitives/README.md) | Object catalog, pick and place primitives, the `manipulation_coordinator` and `mode_orchestrator` nodes, launch files and the Panda UMI reference configuration. |
| [`object_manipulation_primitives_rviz`](object-manipulation-primitives-rviz/README.md) | RViz panel for pick, place, clean-up and the control modes. |

- Maintainer: Javier Felip Leon (javier.felip.leon@intel.com)
- License: Apache-2.0. See [LICENSE](LICENSE).
- Dependencies, with versions and licenses: [DEPENDENCIES.md](DEPENDENCIES.md).

## Build

The packages need `semantic_vision_msgs` and `franka_continuous_gripper_msgs` from
the other RPP repositories in the same workspace (`panda_umi_description` is only
needed on the RViz host to resolve `package://panda_umi_description/meshes/...` URIs).

```bash
cd ~/ros2_ws/src
git clone <repository-url> object-manipulation-primitives
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to object_manipulation_primitives object_manipulation_primitives_rviz
source install/setup.bash
```

`object_manipulation_primitives` is pure Python; the panel package needs Qt 5 and RViz.

## Run

```bash
ros2 launch object_manipulation_primitives manipulation_coordinator.launch.py \
  params_file:=/path/to/manipulation_coordinator.yaml
ros2 launch object_manipulation_primitives mode_orchestrator.launch.py \
  params_file:=/path/to/mode_orchestrator.yaml
rviz2 -d $(ros2 pkg prefix object_manipulation_primitives)/share/object_manipulation_primitives/config/manipulation_operator.rviz
```

Without `params_file` the launch files use the Panda UMI reference configuration in
`config/`. The code defaults are robot neutral, so another robot needs its own parameter
files. The [package README](object-manipulation-primitives/README.md) lists the services,
topics and parameters of both nodes and the catalog format.

## Interfaces used by other components

The RPP deployment runs `ros2 run object_manipulation_primitives manipulation_coordinator`
and `mode_orchestrator` with copies of `config/manipulation_coordinator.yaml` and
`config/mode_orchestrator.yaml`, and opens `config/manipulation_operator.rviz` in RViz.
Operators and scripts use the coordinator's `~/pick`, `~/place`, `~/home`, `~/release`,
`~/cleanup` and `~/cancel` services with the `requested_object_id` and
`requested_placement_area` parameters, and the orchestrator's `~/get_status` service.

## Developing

Follow the RPP coding guidelines: PEP 8 with 100-column lines (ruff with the `E`, `F`, `W`,
`B`, `UP` and `I` rules), type hints on function signatures, Google-style docstrings, an
SPDX header in every file, cyclomatic complexity at most 15 per function (radon for
Python, lizard for C++), and `clang-format` with `object-manipulation-primitives-rviz/.clang-format`.
Run the mode orchestrator tests with `colcon test --packages-select
object_manipulation_primitives` (`object-manipulation-primitives/test/test_mode_orchestrator.py`).
