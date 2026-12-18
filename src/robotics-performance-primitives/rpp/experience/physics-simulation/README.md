# Physics simulation

ROS 2 packages that expose physics engines through one contract. The core node adds and
removes bodies described by URDF, publishes the world state as TF and joint states, and
drives motorized joints through control topics. Engine-specific code lives in provider
packages, which the core node discovers through the `physics_sim.providers` entry-point group.

| Package | Purpose |
| ------- | ------- |
| `physics_sim_interfaces` | Viewer-neutral world-state messages shared by simulators, renderers and other consumers. |
| `physics_sim` | Core ROS 2 node, body spawner, `ros2_control` transport, URDF utilities and the example scene assets. Does not depend on a simulator SDK. |
| `physics_sim_pybullet` | PyBullet provider, registered as the default `pybullet` engine. |
| `physics_sim_mujoco` | MuJoCo 4 (`mujoco-core`) provider, registered as the opt-in `mujoco` engine. |
| `physics_sim_view` | Viser-based web visualizer for the simulated world (see its [README](physics_sim_view/README.md)). |

Other engines (Gazebo, Genesis, ManiSkill, SuperDex) are not in this repository. The
`physics_sim` package still has import shims for them, which fail unless the external provider
packages are installed. The node documentation (parameters, topics, services, provider discovery
and those external engines) is in [physics_sim/README.md](physics_sim/README.md).

## Requirements

- ROS 2 Jazzy on Ubuntu 24.04. Other ROS 2 distributions are not tested.
- ROS dependencies are declared in each `package.xml`. Install them with `rosdep`.
- Python dependencies: [physics_sim/requirements.txt](physics_sim/requirements.txt) (core),
  [physics_sim_mujoco/requirements.txt](physics_sim_mujoco/requirements.txt) (`mujoco-core==4.0.1`), and
  [physics_sim_view/requirements.txt](physics_sim_view/requirements.txt) (viewer). PyBullet is pinned to
  `pybullet==3.2.7` by `physics_sim_pybullet`. Keep `numpy<2` when you use the ROS 2 Jazzy binary packages.
- The core uses `tf_utils` (`infra/tf-utils`). The optional `physics_sim_view` package also uses
  `policy_execution_guardrails_msgs` (`motion/policy-execution-guardrails`). Put the packages you need in the same workspace.
- Third-party dependencies and their licenses are listed in [DEPENDENCIES.md](DEPENDENCIES.md).

## Build

Clone this repository as `physics-simulation` in the `src` folder of a ROS 2 workspace, together with the
RPP packages listed above, then build:

```bash
cd ~/rpp-ws
rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy --skip-keys python3-pybullet
python3 -m pip install 'numpy<2' -r src/physics-simulation/physics_sim/requirements.txt \
  ./src/physics-simulation/physics_sim_pybullet
python3 -m pip install 'numpy<2' -r src/physics-simulation/physics_sim_view/requirements.txt
colcon build --packages-up-to physics_sim physics_sim_view physics_sim_pybullet --symlink-install
source install/setup.bash
```

## Run

Start PyBullet headless with the example scene (an actuated 7-DoF test arm in front of a table):

```bash
ros2 launch physics_sim ros_physics_engine.launch.py gui:=false \
  sim_config_file:=$(ros2 pkg prefix physics_sim)/share/physics_sim/config/example_scene.yaml
```

All launch arguments have defaults: `physics_engine:=pybullet`, `sim_prefix:=physics_sim`,
`paused:=false`, `gui:=true`, `timestep:=0.004`, `n_substeps:=1`, `sim_config_file:=""`.
Set `gui:=false` for headless operation. A nonempty `sim_config_file` starts BodySpawner automatically;
an empty value starts an empty world. Invalid step settings or a missing scene file fail explicitly.

Alternatively, start an empty engine and load a scene separately:

```bash
ros2 launch physics_sim body_spawner.launch.py sim_prefix:=physics_sim \
  config_file:=$(ros2 pkg prefix physics_sim)/share/physics_sim/config/example_scene.yaml
```

Open the optional visualizer in another terminal, then browse to `http://localhost:8080`:

```bash
ros2 launch physics_sim_view visualizer.launch.py
```

### Images and viewer-neutral interfaces

The simulator publishes `physics_sim_interfaces/msg/SimulationState` on
`/<sim_prefix>/simulation_state`. It does not depend on Viser or any particular viewer.
An image-producing viewer or renderer is required for ROS camera output; the interface package
alone does not render images. For the included pyrender adapter (see its
[optional dependencies](physics_sim_view/requirements.txt)):

```bash
ros2 launch physics_sim_view render_engine.launch.py \
  simulation_state_topic:=/physics_sim/simulation_state \
  config_file:=$(ros2 pkg prefix physics_sim_view)/share/physics_sim_view/config/render_engine_config.yaml
```

The example physics scene has no image-camera definitions. The renderer config above defines
`front_camera` and `wrist_camera`; publish their optical frames through TF, or replace it with a
scene containing your camera definitions. Image topics use `/<camera_name>/color/image_raw` and
`/<camera_name>/depth/image_raw`, with corresponding `color/camera_info` and `depth/camera_info`.

Other renderers can consume the same state and scene configuration and publish standard
`sensor_msgs/Image` and `sensor_msgs/CameraInfo` topics. Build only
`--packages-up-to physics_sim physics_sim_pybullet` if you do not need the bundled viewer/renderer.
The messages were moved from `physics_sim_view` to `physics_sim_interfaces`; update and rebuild all
consumers together (see the [migration guide](physics_sim_interfaces/README.md#migration)).

## Test

Source the workspace first. Run each command from the package directory it names.

```bash
cd src/physics-simulation/physics_sim
PHYSICS_SIM_PROVIDER=pybullet python3 -m pytest -q test
python3 test/test_physics_backend_universal.py pybullet --no-gui

cd ../physics_sim_pybullet
python3 -m pytest -q test

cd ../physics_sim_mujoco
python3 -m pytest -q test

cd ../physics_sim_view
python3 -m pytest -q test/unit
python3 -m pytest -q test/integration
```

The viewer integration tests launch their own ROS nodes; they need a working ROS 2 environment.
Provider contract tests support `PHYSICS_SIM_PROVIDER` (`pybullet` or `mujoco`, default `pybullet`).
`colcon test` also runs the style and lint checks, which currently report findings.

## License

Apache-2.0. See [LICENSE](LICENSE). Third-party mesh assets bundled in `physics_sim/meshes/` are listed in
[NOTICE](NOTICE).
