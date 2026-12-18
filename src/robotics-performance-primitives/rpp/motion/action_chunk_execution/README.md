# Action chunk execution

ROS 2 (Jazzy) package that executes the action chunks of a robot policy, such as an Action
Chunking Transformer or a VLA model. The policy publishes timestamped chunks of Cartesian
delta poses, task-space twists or joint velocities; the executor aligns them with the
observation time and publishes velocity and gripper commands at 250 Hz. It also activates
the `ros2_control` motion controllers and the enable gates of the downstream differential
IK and velocity shaping, and draws the planned trajectory in RViz.

| Package | Purpose |
| ------- | ------- |
| [`action_chunk_executor`](action_chunk_executor/README.md) | The executor node, its launch file and the Panda UMI reference configuration. |

- Maintainer: Javier Felip Leon (javier.felip.leon@intel.com)
- License: Apache-2.0. See [LICENSE](LICENSE).
- Dependencies, with versions and licenses: [DEPENDENCIES.md](DEPENDENCIES.md).

## Build

```bash
cd ~/ros2_ws/src
git clone <repository-url> action_chunk_execution
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select action_chunk_executor
source install/setup.bash
```

## Run

```bash
ros2 launch action_chunk_executor action_chunk_executor.launch.py \
  params_file:=/path/to/robot_action_executor.yaml
```

The [package README](action_chunk_executor/README.md) describes the wire format, the
timing semantics, the controller lifecycle, the parameters and a deployment checklist.

## Interfaces used by other components

The RPP manipulation coordinator and mode orchestrator use the executor through
`/action_chunk_executor/prepare` and `/action_chunk_executor/stop` (`std_srvs/Trigger`) and
`/action_chunk_executor/ready` (`std_msgs/Bool`). The RPP deployment runs the node with a
copy of `config/action_chunk_executor.yaml`.

## Developing

Follow the RPP coding guidelines: PEP 8 with 100-column lines (flake8 and ruff), type
hints on function signatures, docstrings, an SPDX header in every file, and cyclomatic
complexity at most 15 per function (radon).
