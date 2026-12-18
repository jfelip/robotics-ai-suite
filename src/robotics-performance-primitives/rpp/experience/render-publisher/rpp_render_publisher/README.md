# rpp_render_publisher

Publishes the color and depth images of simulated cameras with rclcpp through the image_transport
framework, for the Python render node in the same process. One publisher per stream serves the
raw image and its compressed transport, so a consumer chooses the transport by the topic it
subscribes to. No republisher runs between the simulator and the consumers.

The render node selects this module with the `image_transport` parameter (`native`), or the
rclpy publishers with `rclpy`, the default.

## Topics

For each camera `<name>` (base topics use the `topic_prefix`, empty by default):

| Topic | Type | Content |
|---|---|---|
| `/<name>/color/image_raw` | `sensor_msgs/Image` | `rgb8` |
| `/<name>/color/image_raw/compressed` | `sensor_msgs/CompressedImage` | JPEG, `compressed.jpeg_quality` |
| `/<name>/color/camera_info` | `sensor_msgs/CameraInfo` | plumb_bob, zero distortion |
| `/<name>/depth/image_raw` | `sensor_msgs/Image` | `16UC1`, millimetres |
| `/<name>/depth/image_raw/compressedDepth` | `sensor_msgs/CompressedImage` | PNG, `compressedDepth.png_level` |
| `/<name>/depth/camera_info` | `sensor_msgs/CameraInfo` | plumb_bob, zero distortion |

Depth has no JPEG transport: a JPEG cannot hold 16-bit values. Each base topic enables only its
own transports through `<topic>.enable_pub_plugins`, set when the camera is added.

Each stream is served only while it has subscribers. A transport encodes only when a consumer
of that transport is connected. CameraInfo is published with each image, only when that stream
has subscribers.

## Consuming the images

Subscribe to the topic of the transport you need. An image_transport subscriber on the base
topic also works, with `_image_transport:=compressed` (or `compressedDepth`).

```bash
# Raw color on this host
ros2 topic echo /front_yn/color/image_raw --no-arr

# Compressed color for a consumer on another host
ros2 topic hz /front_yn/color/image_raw/compressed
```

Depth `compressedDepth` data starts with a 12-byte header, followed by the PNG stream. Decode it
with `cv2.imdecode(np.frombuffer(msg.data[12:], np.uint8), cv2.IMREAD_UNCHANGED)`.

## Python API

```python
from rpp_render_publisher import RenderImagePublisher

pub = RenderImagePublisher('render_engine_node_images')
pub.add_camera(name='front_yn', frame_id='front_yn_color_optical_frame', width=848, height=480,
               fx=525.0, fy=525.0, cx=424.0, cy=240.0, color=True, depth=True)
pub.has_color_subscribers('front_yn')
pub.publish_color('front_yn', rgb_uint8, sec, nsec)        # (H, W, 3) uint8, C-contiguous
pub.publish_depth('front_yn', depth_uint16_mm, sec, nsec)  # (H, W) uint16
```

`RenderImagePublisher(node_name, topic_prefix='', jpeg_quality=80, png_level=3)`.

`publish_*` checks the frame size and raises `ValueError` on a mismatch. The GIL is released
while the frame is copied and published.

## Threading

Each stream has a worker thread that keeps only the latest frame. The caller copies the frame
and returns at once; the worker encodes and publishes it. A slow encoder drops frames instead of
delaying the render loop.

## Choosing the transport

- Render node: parameter `image_transport` (`rclpy` or `native`), see
  `physics_sim_view/psv_core/image_sinks.py`.
- Simulated robot driver: launch argument `render_image_transport`, passed through to the render
  engine launch. The site sets it under `services.sim-scene.launch_arguments`.

## Build and test

From the workspace root:

```bash
colcon build --packages-select rpp_render_publisher
source install/setup.bash
colcon test --packages-select rpp_render_publisher
colcon test-result --verbose
```

The tests check that an rclpy subscriber receives the raw frames unchanged, that compressed
frames decode to the source, that each stream offers only its own transports, and the size and
camera-name errors.
