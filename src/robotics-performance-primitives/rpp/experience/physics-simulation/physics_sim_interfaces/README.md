# Physics simulation interfaces

Viewer-neutral ROS 2 messages for physics engines, renderers and other world-state consumers.
This package has no simulator SDK, renderer or web-viewer dependency.

| Message | Purpose |
| ------- | ------- |
| `SimulationState` | Timestamped world snapshot containing objects and contacts. |
| `SimulationObject` | Named body, its URDF resource and link visuals. |
| `SimulationLink` | Link name, mesh resource, world pose, scale and visual offset. |
| `ContactInfo` | Contact geometry, wrench, bodies, links and reference frame. |
| `SimulationStatus` | Simulation time, real-time factor, timestep, substeps, pause state and static bodies. |
| `DragCommand` | Viewer drag: a link point pulled toward a world target by a spring force. |

`physics_sim` publishes `physics_sim_interfaces/msg/SimulationState` on
`/<sim_prefix>/simulation_state` and `SimulationStatus` on `/<sim_prefix>/simulation_status`
(2 Hz). It subscribes to `DragCommand` on `/<sim_prefix>/drag_command`. A renderer can subscribe to this topic and publish standard
`sensor_msgs/Image` and `sensor_msgs/CameraInfo` messages without a dependency on
`physics_sim_view`. The interface itself does not generate images.

## Migration

These four messages previously belonged to `physics_sim_view`. Update Python imports to
`from physics_sim_interfaces.msg import SimulationState` (and the other message classes),
C++ namespaces to `physics_sim_interfaces::msg`, and ROS type strings to
`physics_sim_interfaces/msg/SimulationState`. Add `physics_sim_interfaces` to each consumer's
`package.xml`. Rebuild all publishers and subscribers together: the old and new ROS type names
are not wire-compatible, even though the fields are unchanged.

For workspace deployment images, advance the pinned physics-simulation source revision and
the revisions of changed consumer repositories together. A pin predating this package cannot
build the updated Dockerfile; uncommitted changes are not included in pinned source exports.

## Build

```bash
colcon build --packages-select physics_sim_interfaces
source install/setup.bash
ros2 interface show physics_sim_interfaces/msg/SimulationState
```

## License

Apache-2.0. See the [repository license](../LICENSE).
