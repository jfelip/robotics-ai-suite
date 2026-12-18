# physics_sim_pybullet

PyBullet provider for the `physics_sim` ROS 2 contract.

This provider establishes independent package discovery through the
`physics_sim.providers` entry-point group and owns the PyBullet backend
implementation. Shared contract and URDF utilities remain supplied by the
`physics_sim` package during the incremental migration.

The provider owns the PyBullet runtime dependency and declares
`pybullet==3.2.7`. Install this provider only in deployments that select
PyBullet.

The provider must communicate with controllers through `ros2_control`. Any
simulator transport topics are private implementation details below the
configured simulator namespace.

## Install and select

Build the package in the same workspace as `physics_sim`, then select the engine when you launch the core node:

```bash
colcon build --packages-up-to physics_sim physics_sim_pybullet --symlink-install
source install/setup.bash
ros2 launch physics_sim ros_physics_engine.launch.py physics_engine:=pybullet sim_prefix:=physics_sim \
  paused:=false gui:=false timestep:=0.001 n_substeps:=1
```

The provider is registered as the `pybullet` entry point of the `physics_sim.providers` group in
[setup.py](setup.py). `physics_sim` loads it by name and does not import PyBullet itself.

`pybullet_utils.py`, `pybullet_draw.py` and `robotics_utils.py` in this provider are the canonical
utility implementations; import them directly from `physics_sim_pybullet`.

## Test

From this package directory, with the workspace sourced:

```bash
python3 -m pytest -q test
```

The backend-level check for this provider is `python3 ../physics_sim/test/test_physics_backend_universal.py pybullet --no-gui`.

## License

Apache-2.0. See the [repository license](../LICENSE).
