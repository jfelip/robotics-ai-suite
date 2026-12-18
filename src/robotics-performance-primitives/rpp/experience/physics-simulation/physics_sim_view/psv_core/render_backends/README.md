# Render engine backend abstraction

This module provides an abstract interface for render engines in `physics_sim_view`, following the same pattern used in `physics_sim` for physics backend abstraction.

## Overview

The render engine abstraction lets you:

- Render camera images (RGB, depth) from simulation state
- Choose between backends (Pyrender or SAPIEN for offscreen, Viser for interactive)
- Run rendering separately from physics simulation

## Architecture

```text
GenericRenderEngine (abstract base)
├── RenderEnginePyrender  - Offscreen OpenGL rendering via pyrender
├── RenderEngineSapien    - Offscreen Vulkan rendering via SAPIEN (PBR, shadows)
├── RenderEngineViser     - Interactive web-based visualization
└── HybridRenderEngine    - Combines offscreen + interactive
```

## Backends

### Pyrender backend (`RenderEnginePyrender`)

Offscreen rendering using pyrender with automatic EGL/OSMesa detection for headless environments.

Capabilities:

- RGB and depth image output
- Automatic headless rendering setup (EGL preferred, OSMesa fallback)
- URDF mesh loading with Collada fixes
- Box, sphere, cylinder, and capsule shape support

Usage:

```python
from psv_core.render_backends import create_render_engine, CameraIntrinsics

engine = create_render_engine('pyrender')
engine.start()

# Add bodies and cameras
engine.add_body('robot', '/path/to/robot.urdf')
engine.add_camera('cam1', 'camera_frame', 
                  CameraIntrinsics(640, 480, 525, 525, 320, 240))

# Render
color, depth = engine.render_camera('cam1')
```

### SAPIEN backend (`RenderEngineSapien`)

Offscreen rendering with the SAPIEN 3 renderer, a C++ Vulkan rasterizer, through the `sapien`
Python package. Use it when cameras must run at high rates. The rendering runs in C++, so the
per-camera cost does not grow with the number of draw calls in Python.

Capabilities:

- RGB (uint8) and metric depth (float32, metres; 0 where nothing is hit), matching the pyrender backend
- PBR materials, ambient, key and fill lights, and shadows from the key light
- One scene upload per frame: every camera sees the same simulation state, and all
  cameras are queued on the GPU together
- Meshes load through Assimp (OBJ, STL, PLY, glTF); Collada files are converted to GLB with the
  shared loader, so their unit scale matches the pyrender backend
- Box, sphere, cylinder, and capsule shapes from the same unit meshes as pyrender
- Interactive viewer: `create_viewer()` opens a SAPIEN window on the camera scene (see the package
  README, `show_gui`). Render bodies registered with `register_overlay()` are hidden while the
  cameras render, so viewer overlays never reach the images

Measured performance with five cameras (four 848x480, one 424x240), 40 robot and object meshes,
and color plus depth read back each frame is 14.8 ms per frame (67.8 FPS) on an Intel Core Ultra
X7 358H (Panther Lake / Arc B390) iGPU and 23.8 ms per frame (42.0 FPS) on an Intel Core Ultra 7
155H (Meteor Lake-P) iGPU with Mesa ANV, against 76.2 ms for the pyrender backend. Depth agrees
with pyrender to 0.4 mm (median).

Usage:

```python
engine = create_render_engine('sapien')  # optional: shader='minimal', device='pci:0000:00:02.0'
```

```bash
ros2 launch physics_sim_view render_engine.launch.py backend:=sapien
```

Requirements: `pip install sapien==3.0.3` (Apache-2.0) and a hardware Vulkan driver (such as
Intel Mesa ANV).
When `backend='auto'`, `factory.py` probes `libvulkan.so.1` for an integrated or discrete GPU
(excluding software rasterizers such as `llvmpipe`) and passes its PCI address to SAPIEN.
In `rpp-simulation` containers, `mesa-vulkan-drivers` provides the Intel ANV ICD, and the
implicit layer `VK_LAYER_RPP_svulkan2_anv_compat` (installed under
`/usr/share/vulkan/implicit_layer.d/`) works around two `svulkan2` / Intel ANV incompatibilities
(hiding `VK_KHR_ray_tracing_pipeline`/`VK_KHR_shader_clock` when `shaderDeviceClock` is
unsupported, and invalidating non-coherent `HOST_CACHED` staging memory before host readback;
set `RPP_DISABLE_ANV_COMPAT_LAYER=1` to bypass).

### Viser backend (`RenderEngineViser`)

Interactive 3D visualization accessible through a web browser.

Capabilities:

- Real-time web-based 3D viewer
- Interactive camera control
- Debug frame visualization
- No image output (use Pyrender or SAPIEN for camera images)

Usage:

```python
from psv_core.render_backends import create_render_engine

engine = create_render_engine('viser', port=8080)
engine.start()

# Open browser to http://localhost:8080

# Add bodies
engine.add_body('robot', '/path/to/robot.urdf')

# Update from simulation (called repeatedly)
engine.update_link_poses('robot', link_states)
```

### Hybrid mode

Combines both backends for development: Pyrender for camera images and Viser for debugging.

```python
from psv_core.render_backends.factory import create_hybrid_engine

engine = create_hybrid_engine(
    offscreen_backend='pyrender',
    interactive_backend='viser',
    interactive_port=8080,
)
engine.start()

# Updates go to both engines
engine.update_link_poses('robot', link_states)

# Camera images come from pyrender
color, depth = engine.render_camera('cam1')
```

## ROS 2 integration

### RenderEngineNode

A ROS 2 node that subscribes to `SimulationState` messages and publishes camera images.

Launch examples:

```bash
# Pyrender only (for camera image generation)
ros2 launch physics_sim_view render_engine.launch.py backend:=pyrender

# Viser only (for visualization)
ros2 launch physics_sim_view render_engine.launch.py backend:=viser viser_port:=8080

# Hybrid (both)
ros2 launch physics_sim_view render_engine.launch.py backend:=hybrid
```

Parameters:

| Parameter                | Default             | Description                                           |
| ------------------------ | ------------------- | ----------------------------------------------------- |
| `backend`                | `pyrender`          | Backend: `auto`, `pyrender`, or `sapien`              |
| `config_file`            | ``                  | Path to YAML config with camera definitions           |
| `simulation_state_topic` | `/simulation_state` | Topic for `SimulationState` messages                  |
| `render_mode`            | `sync`              | `sync` (on state update) or `async` (fixed rate)      |
| `render_rate`            | `30.0`              | Render rate in Hz for async mode                      |
| `viser_port`             | `8080`              | Port for Viser web server                             |
| `viser_host`             | `0.0.0.0`           | Host for Viser web server                             |

Published topics:

- `/<camera_name>/color/image_raw` (`sensor_msgs/Image`)
- `/<camera_name>/depth/image_raw` (`sensor_msgs/Image`)
- `/<camera_name>/camera_info` (`sensor_msgs/CameraInfo`)

## Configuration

### Camera configuration (YAML)

```yaml
cameras:
  - name: "front_camera"
    frame_id: "front_camera_optical_frame"
    width: 640
    height: 480
    fx: 525.0
    fy: 525.0
    cx: 320.0
    cy: 240.0
    near: 0.01
    far: 10.0
    publish_color: true
    publish_depth: true
    publish_rate: 30.0
    supersample: 1
```

`publish_rate` is the Hz at which that camera renders and publishes, for its color and depth streams. The render loop runs at `render_rate`, so a camera is capped by both. Each camera keeps a fixed publish slot, so a stalled render does not burst the missed frames.

`supersample` (whole number, default 1, off) anti-aliases a camera: it is rendered at that multiple of its resolution, and the color image is area-averaged down to `width` x `height`. Depth keeps one sample per pixel, so object edges get no mixed depths. The published images and `camera_info` keep the configured size and intrinsics. A renderer samples each pixel at one point, so without it fine texture aliases into speckle, and detectors trained on real images miss small textured objects: in the pick-and-sort scene, the COCO detector of the RPP semantic pipeline scores the apples 0.05 to 0.11 at `supersample: 1` and 0.38 to 0.68 at 2. The render and readback cost grows with the square of the factor. A `physics_sim` scene sets it in a camera sensor's `params`.

## Headless rendering

The Pyrender backend detects and configures headless rendering:

1. **EGL** (preferred). Uses Mesa/hardware EGL for GPU-accelerated rendering without display.
2. **OSMesa.** Software rendering fallback.

Set the `PYOPENGL_PLATFORM` environment variable to force a specific backend:

```bash
export PYOPENGL_PLATFORM=egl  # Force EGL
export PYOPENGL_PLATFORM=osmesa  # Force OSMesa
```

## Key considerations

### Synchronized vs async rendering

- **Sync mode** (default). Renders on each `SimulationState` update for deterministic results.
- **Async mode.** Renders at a fixed rate and may skip frames if simulation is faster.

### Mesh caching

Meshes are cached globally to avoid redundant loading:

```python
from psv_core.render_backends import get_mesh_cache

cache = get_mesh_cache(max_memory_mb=500)
stats = cache.get_stats()
print(f"Cache hit rate: {stats['hit_rate']:.1%}")
```

### Coordinate conventions

- **ROS camera frame.** X-right, Y-down, Z-forward (optical frame).
- **OpenGL camera.** X-right, Y-up, Z-back (looks along -Z).

The Pyrender backend converts between conventions automatically.

## Dependencies

Required:

- `trimesh`, mesh loading
- `numpy`, array operations
- `scipy`, transformations

For Pyrender backend:

- `pyrender`, OpenGL rendering
- `PyOpenGL`, OpenGL bindings
- EGL or OSMesa for headless rendering

For SAPIEN backend:

- `sapien` 3.0.3, Vulkan rendering
- A hardware Vulkan driver (`mesa-vulkan-drivers` in `rpp-simulation` containers)

For Viser backend:

- `viser`, web-based 3D visualization

## Example integration

```python
import rclpy
from psv_core.render_backends import create_render_engine, CameraIntrinsics

# Create hybrid engine
engine = create_render_engine('hybrid', interactive_port=8080)
engine.start()

# Add camera
engine.add_camera('wrist_cam', 'wrist_camera_optical',
                  CameraIntrinsics(640, 480, 525, 525, 320, 240))

# In SimulationState callback:
def on_simulation_state(msg):
    engine.update_from_simulation_state(msg)
    
    # Get camera images
    color, depth = engine.render_camera('wrist_cam')
    
    # Publish or process images...
```
