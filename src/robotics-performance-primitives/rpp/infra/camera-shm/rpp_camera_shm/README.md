# Camera shared-memory transport

This package owns the reusable Linux memfd ring, AF_UNIX FD server and C++/Python
subscribers. It depends on `rpp_camera_msgs`, not a capture driver or camera SDK.

```cpp
#include <rpp_camera_shm/shared_memory_region.hpp>
#include <rpp_camera_shm/shm_frame_subscriber.hpp>
#include <rpp_camera_msgs/msg/shared_memory_frame.hpp>
```

```python
from rpp_camera_msgs.msg import SharedMemoryFrame, SharedMemoryRegion
from rpp_camera_shm.shm_subscriber import SharedMemoryFrameSubscriber
```

CMake consumers use `find_package(rpp_camera_shm REQUIRED)` and
`find_package(rpp_camera_msgs REQUIRED)` with `ament_target_dependencies`.
Producers link `rpp_camera_shm::rpp_camera_shm` for ring allocation. The
`RegionSlotLease` definition is owned here, not by an IPU type adapter.

## Preserved contract

- `/<camera>/<stream>/shm/region`: reliable, transient-local descriptor.
- `/<camera>/<stream>/shm/frame`: best-effort frame notification.
- Pixels stay in the ring; notification messages contain metadata only.
- FD transfer uses the existing 24-byte `USMF`, version 1 handshake.
- Consumers validate region identity; producers publish a fresh descriptor when
  recreating a ring.
- Views are borrowed, not owned. Use them within the callback or copy them.
  In-process leases protect slots but do not extend the allocation lifetime;
  cross-process consumers remain subject to the ring's existing overwrite window.
- The default `${XDG_RUNTIME_DIR}/camera_shm` or `/tmp/camera_shm` socket
  directory is used when `socket_dir` is unset. Consumers read the advertised
  `socket_path` from the latched `SharedMemoryRegion` descriptor.

## Producers without a camera driver

`rpp_camera_shm::ShmFramePublisher` (`rpp_camera_shm/shm_frame_publisher.hpp`) publishes
`sensor_msgs/Image` frames on the same region and frame topics. It keeps the legacy
`prepare`/`publish` surface and wraps `SharedMemoryRegion`, so the wire protocol is unchanged.
The `image_to_shm_bridge` node uses it to republish image topics:

```bash
ros2 run rpp_camera_shm image_to_shm_bridge --ros-args \
  -p input_topics:='[/front_yn/color_bgra/image_raw]'
```

A node named `image_to_shm_bridge` publishes `/front_yn/color/shm/{region,frame}` for input
`/front_yn/color_bgra/image_raw`. The simulator, the pole-camera TSDF launch, the semantic
tests, and external camera republishers can use it.

## Image resize and PNG compression nodes

This package also installs two robot-neutral image adapters for policy and VLA streams:

- `shm_image_compressor` (`ros2 run rpp_camera_shm shm_image_compressor`): reads multiple
  camera streams (`input_transport` = `shm`, `image`, or `compressed`), resizes each frame
  to `output_width` x `output_height` (default `320` x `180`), and publishes PNG
  `sensor_msgs/msg/CompressedImage` messages.
- `image_resize_compressor` (`ros2 run rpp_camera_shm image_resize_compressor`): reads a
  single camera stream (`input_format` = `image` or `compressed`), resizes it, and publishes
  a PNG `sensor_msgs/msg/CompressedImage` message.

## Build and test without camera drivers

From the repository root:

```bash
colcon build --base-paths rpp/infra/camera-shm/rpp_camera_msgs rpp/infra/camera-shm/rpp_camera_shm
source install/setup.bash
colcon test --packages-select rpp_camera_shm
colcon test-result --verbose
```

Tests cover message identity, slot leases, padded rows, late subscription,
invalid/stale frame notifications, and C++ producer/Python reader recovery after
a producer restart. See the [message contract](../rpp_camera_msgs/README.md)
for the wire and topic specification.
