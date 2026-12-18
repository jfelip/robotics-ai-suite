# rpp_camera_capture

USB RealSense camera capture node for ROS 2 Jazzy.

`rpp_camera_capture` opens configured RealSense USB devices (`D455` exterior
cameras and `D405` wrist camera) through `librealsense2`, aligns depth frames
to the color stream, publishes standard ROS 2 `sensor_msgs/Image`,
`sensor_msgs/CameraInfo`, and static optical transforms, and optionally shares
frames locally over `rpp_camera_shm` shared-memory rings.

Custom or non-USB camera transports (for example GMSL/MIPI pipelines) are not
bundled here; users with custom camera hardware should run an external capture
or republisher node that publishes standard `sensor_msgs/Image` and
`sensor_msgs/CameraInfo` (or `rpp_camera_msgs` shared-memory topics) using the
same topic contract below.

## Nodes

### `camera_capture_node`

Multi-camera USB RealSense capture node.

CLI utility mode:

```bash
ros2 run rpp_camera_capture camera_capture_node --list-devices
```

Launch file:

```bash
ros2 launch rpp_camera_capture camera_capture.launch.py \
  camera_config:=/path/to/usb_cameras.yaml
```

## Outputs

Exterior camera roles (`<role>`, e.g., `front_yp`, `back_yp`, `front_yn`,
`back_yn`) publish under `/<role>`. The `wrist` (`D405`) role publishes under
`/d405/d405` with frame prefix `d405`.

| Topic                                            | Type                                   | Notes                                                |
| ------------------------------------------------ | -------------------------------------- | ---------------------------------------------------- |
| `<prefix>/color/image_raw`                       | `sensor_msgs/msg/Image`                | `bgra8`; published lazily when subscribers exist     |
| `<prefix>/color/camera_info`                     | `sensor_msgs/msg/CameraInfo`           | SensorData QoS                                       |
| `<prefix>/color/shm/region`                      | `rpp_camera_msgs/msg/SharedMemoryRegion` | Latched (`TRANSIENT_LOCAL`) descriptor             |
| `<prefix>/color/shm/frame`                       | `rpp_camera_msgs/msg/SharedMemoryFrame`  | Per-frame ring slot notification (`BEST_EFFORT`)   |
| `<prefix>/aligned_depth_to_color/image_raw`      | `sensor_msgs/msg/Image`                | `16UC1` (mm); published when depth is enabled        |
| `<prefix>/aligned_depth_to_color/camera_info`    | `sensor_msgs/msg/CameraInfo`           | SensorData QoS; published when depth is enabled      |
| `<prefix>/aligned_depth_to_color/shm/region`     | `rpp_camera_msgs/msg/SharedMemoryRegion` | Latched descriptor; published when depth is enabled |
| `<prefix>/aligned_depth_to_color/shm/frame`      | `rpp_camera_msgs/msg/SharedMemoryFrame`  | Per-frame notification; when depth is enabled      |
| `/tf_static`                                     | `tf2_msgs/msg/TFMessage`               | `<frame_prefix>_link` to `<frame_prefix>_color_optical_frame` |

## Parameters

| Parameter                     | Type          | Default               | Description                                                 |
| ----------------------------- | ------------- | --------------------- | ----------------------------------------------------------- |
| `camera_names`                | `string[]`    | `[]`                  | Ordered list of camera roles (required)                     |
| `socket_dir`                  | `string`      | `/run/rpp/camera_shm` | Absolute directory for shared-memory FD-passing sockets     |
| `shm_slots`                   | `int`         | `16`                  | Ring buffer slot count (`2..256`)                           |
| `frame_timeout_ms`            | `int`         | `10000`               | Frame wait timeout in milliseconds (`1000..60000`)          |
| `reconnect_attempts`          | `int`         | `3`                   | Reconnect retries before failing the node (`0..10`)         |
| `publish_image_raw`           | `bool`        | `true`                | Enable lazy `sensor_msgs/Image` publication                 |
| `capture_backend`             | `string`      | `usb`                 | Read-only backend check (only `usb` is supported)           |
| `cameras.<role>.serial`       | `string`      | `""`                  | Explicit unique numeric RealSense SDK serial (required)     |
| `cameras.<role>.model`        | `string`      | `D455` (`D405` wrist) | Expected RealSense model (`D455` or `D405`)                 |
| `cameras.<role>.color_profile`| `string`      | `1280x720x15` (`424x240x30` wrist) | `WIDTHxHEIGHTxFPS` color stream profile        |
| `cameras.<role>.depth_profile`| `string`      | `1280x720x15` (`424x240x30` wrist) | `WIDTHxHEIGHTxFPS` depth stream profile        |
| `cameras.<role>.enable_depth` | `bool`        | `true` (`false` wrist)| Enable depth stream aligned to color                        |

## Build and test

```bash
colcon build --packages-select rpp_camera_msgs rpp_camera_shm rpp_camera_capture
colcon test --packages-select rpp_camera_capture
colcon test-result --verbose
```
