# Physics sim view

Simulated RGB-D camera render engine (SAPIEN Vulkan and PyRender) and interactive SAPIEN viewer
for ROS 2 physics simulations.

## Overview

`physics_sim_view` subscribes to `physics_sim_interfaces/msg/SimulationState` and renders simulated
RGB-D cameras (via SAPIEN Vulkan PBR or PyRender offscreen OpenGL), publishing standard ROS 2
`Image`/`CameraInfo` or shared-memory streams. When launched with `show_gui:=true` on the SAPIEN
backend, it also opens an interactive simulator viewer window on the same rendered scene.

## Installation

### Prerequisites

- ROS 2 Jazzy (the tested distribution)
- Python 3.10+

### Dependencies

```bash
pip install -r requirements.txt
```

`requirements.txt` also documents two optional steps. The pyrender render backend needs
`pip install --no-deps 'pyrender>=0.1.45' && pip install 'PyOpenGL>=3.1.7'`. The SAPIEN render
backend (`backend:=sapien`, a Vulkan rasterizer for high camera rates) needs
`pip install sapien==3.0.3` and a Vulkan driver.

### Build

```bash
colcon build --packages-select physics_sim_view
source install/setup.bash
```

## Usage

### Launching the render engine

```bash
ros2 launch physics_sim_view render_engine.launch.py \
  simulation_state_topic:=/physics_sim/simulation_state \
  config_file:=$(ros2 pkg prefix physics_sim_view)/share/physics_sim_view/config/render_engine_config.yaml
```

### Simulator viewer (render engine window)

With `show_gui:=true` the render engine (`render_engine.launch.py`, or the robot launch files with
`show_gui`) opens a window on the same scene its cameras render. It needs the SAPIEN backend and a
display; on another backend it logs a warning and runs headless. Overlays never appear in the
camera images: the engine hides them while the cameras take their pictures.

| Input                        | Action                                                       |
|------------------------------|--------------------------------------------------------------|
| Left drag                    | Orbit around the focus point                                 |
| Right or middle drag         | Pan                                                          |
| Scroll                       | Zoom; with Shift, in finer steps                             |
| `F`                          | Focus on the point under the cursor                          |
| Ctrl + left drag on a body   | Pull the grabbed point toward the cursor with a spring force |
| `Esc`                        | Release the drag                                             |
| `C`                          | Toggle the camera overlay: frustums, publish rates and frames |
| `W`                          | Toggle contacts and collision meshes together                |
| `Tab`                        | Show the last image of the next camera, then none            |

The **Simulation** panel shows the simulation time, the real-time factor, the physics timestep,
substeps and rate, and the viewer and camera rates. The **Viewer** panel has the overlay toggles
(cameras, contacts and collision meshes, each on its own), a filter for the contacts of the
selected body (the last one focused or dragged), the contact arrow scale and the drag stiffness.

- Drags are `physics_sim_interfaces/DragCommand` messages on `<sim_prefix>/drag_command`. The physics
  engine applies the spring on every step (see `physics_sim`). Static bodies cannot be dragged;
  robot links can, and their controllers resist.
- Contact arrows start at the contact point and point along the normal; their length grows with the
  force and their colour goes from green to red.
- Collision meshes are the URDF `<collision>` elements, drawn translucent. A physics engine can
  simulate a simplified shape (PyBullet uses the convex hull of a mesh on a moving body), and a
  link without a visual has no pose in `SimulationState`, so its collision mesh is not drawn.
- The camera overlay draws each simulated camera's frustum in its own colour, from its pose
  (see **Camera mounts** under Architecture) and intrinsics. The two image edges that meet at
  pixel (0, 0) are red along the image x axis and green along the image y axis, and a small
  white sphere marks that pixel.
  The tag shows the camera name and the images per second it publishes now, the resolution
  and encoding of the image, the topic it is published to, and the frame it is attached to.
  A camera without a pose (no mount and no TF to `world`) has no frustum; the **Simulation**
  panel names it.
- `Tab` cycles an image panel through the cameras, in the lower right of the window: the image
  is the last one the camera rendered, so the viewer does not render again. The panel shows
  each new image at the viewer rate, with or without the camera overlay. The panel is
  empty for a camera that has not rendered yet, and a camera renders only while something
  subscribes to its topics. A new image costs the viewer about 2 ms, to copy it to the GPU.
- Overlay edges are aliased (jagged). SAPIEN's multisampling does not change its output in this
  version: the camera and window pictures are pixel-identical at 1 and 4 samples, even when the
  setting is made before the renderer is created. Anti-aliasing needs another route, such as a
  post-process shader or ray tracing. Multisampling itself costs nothing measurable.
- Closing the window leaves the cameras running.
- The viewer draws in the same loop as the cameras. A frame that takes over 0.25 s waited
  for the display, for example the 1 Hz refresh of a blanked or locked screen. The viewer
  then waits 2 s before its next frame, doubling up to 16 s while frames keep blocking, so
  the cameras keep their rate. The full rate returns after 3 s without a blocked frame, so
  after the screen wakes the window can take up to 16 s to update again.

| Parameter                | Default            | Meaning                                  |
|--------------------------|--------------------|------------------------------------------|
| `show_gui`               | `false`            | Open the viewer window                   |
| `viewer_rate`            | `30.0`             | Viewer frames per second                 |
| `viewer_width`, `viewer_height` | `1280`, `720` | Window size in pixels                 |
| `viewer_eye`, `viewer_target` | `[1.8, -1.2, 1.3]`, `[0, 0, 0.3]` | Initial camera position and focus [m] |
| `viewer_show_contacts`   | `false`            | Contact overlay on at start              |
| `viewer_show_collisions` | `false`            | Collision-mesh overlay on at start       |
| `viewer_show_cameras`    | `false`            | Camera overlay on at start               |

`viewer_rate` can be raised to 60 for smoother motion. The viewer draws in the same loop as the
cameras, so every viewer frame takes time from the render loop that also renders the cameras.

## Architecture

`physics_sim_interfaces` owns the simulation-state messages. The render engine and viewer consume
that neutral interface; the physics engine does not depend on this package. Publishers and
consumers must be rebuilt together after migrating from `physics_sim_view.msg` to
`physics_sim_interfaces.msg` (see the [migration guide](../physics_sim_interfaces/README.md#migration)).

- **RenderEngineNode** (`psv_core/render_engine_node.py`): ROS 2 node rendering RGB-D cameras from
  `SimulationState` via SAPIEN or PyRender.
- **Render backends** (`psv_core/render_backends/`): Backend abstraction (`GenericRenderEngine`),
  mesh cache, SAPIEN Vulkan backend, and PyRender OpenGL backend.
- **Viewer** (`psv_core/viewer/`): Renderer-independent orbit camera, input handling, drag geometry,
  overlays and display text; `sapien_viewer.py` is the SAPIEN window and `viewer_bridge.py` its ROS
  side. Backends open it through `GenericRenderEngine.create_viewer()`.
- **Collision geometry** (`psv_core/collision_geometry.py`): URDF collision meshes for overlays.
- **Camera mounts** (`psv_core/camera_mounts.py`): a camera frame that hangs from a link of the
  simulation state through fixed URDF joints, such as the wrist camera, takes its pose from that
  link in the same state the robot is drawn from. Other cameras take their pose from TF.

## Testing

Source the workspace, then run from this package directory:

```bash
python3 -m pytest -q test/unit
```

`colcon test --packages-select physics_sim_view` also runs the style and lint checks, which
currently report findings.

## License

Apache-2.0. See the [repository license](../LICENSE).
