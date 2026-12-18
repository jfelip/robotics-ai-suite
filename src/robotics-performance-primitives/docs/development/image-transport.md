# Image transport

Camera drivers and the simulator renderer produce color and depth streams that
perception, calibration, and policy nodes read on the same machine or over a
network link. RPP provides three transport modes: `shm`, `image`, and
`compressed`.

## Transport modes

| Mode         | Mechanism                                                  | Topics                                                                        | Scope                    |
| ------------ | ---------------------------------------------------------- | ----------------------------------------------------------------------------- | ------------------------ |
| `shm`        | Linux anonymous `memfd` ring and `AF_UNIX` socket passing  | `/<cam>/<stream>/shm/region`, `/<cam>/<stream>/shm/frame`                     | Same host and containers |
| `image`      | Uncompressed `sensor_msgs/msg/Image` over ROS 2 DDS        | `/<cam>/color/image_raw`, `/<cam>/{depth,aligned_depth_to_color}/image_raw`   | Same host or remote host |
| `compressed` | ROS 2 `image_transport` JPEG and `compressedDepth` plugins | `/<cam>/color/image_raw/compressed`, `/<cam>/depth/image_raw/compressedDepth` | Same host or remote host |

### NOTE: On Lyrical the zero-copy image transport should migrate to the rosidl::Buffer type.


### Shared memory

The [rpp_camera_shm](../../rpp/infra/camera-shm/rpp_camera_shm/README.md) and
[rpp_camera_msgs](../../rpp/infra/camera-shm/rpp_camera_msgs/README.md) packages
move image frames between processes on one Linux host without serializing pixel
bytes through DDS.

1. A producer creates one anonymous `memfd` per stream, maps it into memory as a
   contiguous ring of `N` fixed-size slots, and listens on an `AF_UNIX`
   `SOCK_STREAM` rendezvous socket. The default deployment socket directory is
   `/run/rpp/camera_shm`.
2. The producer publishes a `rpp_camera_msgs/msg/SharedMemoryRegion` message on
   `/<cam>/<stream>/shm/region` with reliable and transient-local QoS. The
   message advertises `socket_path`, `n_slots`, `slot_size`, and the region ID.
3. Each consumer subscribes through `rpp_camera_shm::ShmFrameSubscriber` in C++
   or `SharedMemoryFrameSubscriber` in Python. The subscriber connects to
   `socket_path`, receives the `memfd` file descriptor over `SCM_RIGHTS` with a
   24-byte `USMF` version 1 handshake, and calls `mmap` on the file descriptor.
4. For each new frame, the producer writes pixel bytes into the next ring slot
   and publishes a metadata-only `rpp_camera_msgs/msg/SharedMemoryFrame` message
   on `/<cam>/<stream>/shm/frame` with best-effort QoS.
5. The consumer reads the slot offset from the notification and accesses the
   mapped pixels in place. Views are borrowed, so the consumer uses the buffer
   inside the callback or copies it. In-process `RegionSlotLease` objects block
   slot reuse while held, whereas cross-process readers rely on the ring depth
   window.

Docker Compose deployments share `memfd` descriptors across container boundaries
by bind-mounting the host socket directory to `/run/rpp/camera_shm` inside every
shared-memory producer and consumer container.
[compose.py](../../deployment/render/compose.py) adds this mount to
`camera-capture`, `sim-scene`, `scene-geometry`, `semantic-perception`, and
`policy-cameras`.

Producers that publish only `sensor_msgs/msg/Image` can feed shared-memory
consumers through the `image_to_shm_bridge` node in `rpp_camera_shm`. The bridge
subscribes to `/<cam>/<stream>/image_raw` and republishes frames on
`/<cam>/<stream>/shm/region` and `/<cam>/<stream>/shm/frame`.

### Uncompressed DDS

In `image` mode, producers publish `sensor_msgs/msg/Image` messages over ROS 2
DDS and consumers subscribe to those topics with `SensorDataQoS`. This mode
crosses network boundaries without encoding overhead. Four 848x480 pole RGB-D
cameras and one 424x240 wrist RGB camera at 30 Hz generate 253.4 MB/s, which
exceeds a 1 GbE link. See
[Measured bandwidth and compute](#measured-bandwidth-and-compute) for full
bandwidth and CPU figures.

### Compressed DDS

In `compressed` mode, producers encode frames with ROS 2 `image_transport`
plugins and consumers decode them through `image_transport::create_subscription`.

- Color streams use `image_transport/compressed` with JPEG encoding at quality
  80 by default.
- Depth streams use `image_transport/compressedDepth` for 16-bit `16UC1`
  millimetre values. JPEG cannot store 16-bit depth, so the plugin encodes depth
  with lossless RVL or PNG. PNG depth encoding on four 30 Hz streams consumes
  more than 1.7 CPU cores, so split-host deployments leave depth uncompressed as
  `image` unless both hosts support RVL and you enable depth compression.

Cross-host deployments run CycloneDDS with unicast peers on a dedicated wired
interface and enlarged socket buffers and writer history watermarks, including
`SocketReceiveBufferSize`, `SocketSendBufferSize`, and `WhcHigh`. See
[rpp_sim_host.sh](../../scripts/rpp_sim_host.sh) for the generated CycloneDDS
configuration.

## Image producers

### Hardware USB cameras

`camera_capture_node` in
[rpp_camera_capture](../../rpp/perception/rpp-camera-capture/README.md) opens
configured RealSense USB cameras through `librealsense2`, aligns depth to
color, and publishes static optical transforms.

- Exterior D455 cameras publish under `/<role>`, such as `/front_yn`.
- The wrist D405 camera publishes under `/d405/d405`.
- Every enabled stream writes into a `rpp_camera_shm` ring and publishes
  `shm/region`, `shm/frame`, and `camera_info`.
- When `publish_image_raw` is `true`, the node also advertises
  `sensor_msgs/msg/Image` on `<prefix>/<stream>/image_raw` and publishes frames
  only when at least one subscriber is connected.
- `camera_capture_node` does not encode `image_transport/compressed` streams.

### Simulator renderer

The SAPIEN render node in `physics_sim_view` hands NumPy color and depth arrays
to a pluggable `ImageSink` defined in
[image_sinks.py](../../rpp/experience/physics-simulation/physics_sim_view/psv_core/image_sinks.py).
[sim_scene.launch.py](../../rpp/robot-descriptions/robot-panda-umi/panda_umi_description/launch/sim_scene.launch.py)
selects the sink and helper bridges from the `camera_transport` launch argument.

| `camera_transport` | Render sink       | Active publisher plugins and bridges                                                                                                          |
| ------------------ | ----------------- | --------------------------------------------------------------------------------------------------------------------------------------------- |
| `shm`              | `RclpyImageSink`  | Publishes raw `rgb8` and `16UC1` topics, converts color to `bgra8`, relays depth to `aligned_depth_to_color`, and runs `image_to_shm_bridge`  |
| `image`            | `NativeImageSink` | `rpp_render_publisher` with `image_transport/raw` on color and depth                                                                          |
| `compressed`       | `NativeImageSink` | `rpp_render_publisher` with `image_transport/compressed` on color and `raw` or `compressedDepth` on depth                                     |

`NativeImageSink` calls
[rpp_render_publisher](../../rpp/experience/render-publisher/rpp_render_publisher/README.md),
an in-process C++ `rclcpp` module that releases the Python GIL while publishing.
Each camera stream owns a worker thread that keeps only the latest frame so a
slow encoder drops frames instead of blocking the render loop. Each stream
checks subscriber counts before encoding and restricts `image_transport` to one
plugin through `<topic>.enable_pub_plugins`.

## Image consumers

Every camera-consuming node selects its input transport through a ROS parameter.

| Component                 | Executable                    | Parameter names                            | Supported values             | Default |
| ------------------------- | ----------------------------- | ------------------------------------------ | ---------------------------- | ------- |
| Scene geometry TSDF       | `tsdf_esdf_snapshot_provider` | `image_transport`                          | `shm`, `image`, `compressed` | `shm`   |
| Semantic 2D inference     | `vision_infer_node`           | `image_transport`                          | `shm`, `image`, `compressed` | `shm`   |
| Semantic 3D surflets      | `semantic_surflet_node`       | `image_transport`, `depth_image_transport` | `shm`, `image`, `compressed` | `shm`   |
| Online camera calibration | `online_calibration_node`     | `input_policy.image_transport`             | `shm`, `image`, `compressed` | `shm`   |
| Policy image compressor   | `shm_image_compressor`        | `input_transport`                          | `shm`, `image`, `compressed` | `shm`   |
| VLA policy runtime        | `pi05_leader_runtime`         | `image_transport`                          | `shm`, `image`, `compressed` | `shm`   |

### Local TSDF on the same host

`tsdf_esdf_snapshot_provider` in `tsdf_esdf_ros` builds multi-camera depth
snapshots for TSDF and ESDF reconstruction. When running on the same host as the
camera driver or local simulator, `filtered_esdf_pipeline.launch.py` defaults
`image_transport` to `shm`.

- The node creates one `rpp_camera_shm::ShmFrameSubscriber` per camera on
  `/{camera_id}/aligned_depth_to_color/shm/region` and
  `/{camera_id}/aligned_depth_to_color/shm/frame`.
- It maps the producer's `memfd` rings over `/run/rpp/camera_shm` and reads
  16-bit depth pixels from shared memory.
- `CameraInfo` and TF transforms arrive over standard DDS topics.
- When you set `image_transport` to `image`, the node subscribes to
  `sensor_msgs/msg/Image`. When you set it to `compressed`, the node subscribes
  through `image_transport::create_subscription` with the `compressedDepth`
  transport.

### Remote semantic segmentation on another host

Semantic perception runs two camera-consuming executables from
`semantic_vision_ros`. `vision_infer_node` reads RGB streams for 2D instance
segmentation, and `semantic_surflet_node` reads paired RGB and depth streams to
lift masks into 3D surflets.

Because `memfd` file descriptors and `AF_UNIX` sockets cannot cross hosts,
remote semantic perception uses DDS transport. When running split-host
simulation with `scripts/rpp_sim_host.sh` on the simulator machine and
`scripts/rpp_host_demo.py --sim-host` on the perception host:

- `vision_infer_node` runs with `image_transport:=compressed` and decodes JPEG
  frames from `/<camera>/color/image_raw/compressed` through
  `image_transport::create_subscription`.
- `semantic_surflet_node` runs with `image_transport:=compressed` for color and
  `depth_image_transport:=image` for depth by default.
- When you pass `--depth-compression rvl` on the perception host and
  `--compress-depth true` on the simulator host, `semantic_surflet_node` sets
  `depth_image_transport:=compressed` and decodes RVL frames from
  `/<camera>/depth/image_raw/compressedDepth`.

### Policy cameras and VLA adapters

The VLA runtime reads downscaled 320x180 PNG frames on
`/<camera>/color/image_raw_c/compressed`. On the stack host,
`shm_image_compressor` processes exterior cameras `back_yp` and `back_yn`, and
`image_resize_compressor` processes the wrist camera `d405`. Both adapters
accept `shm`, `image`, or `compressed` input and publish identical PNG
`CompressedImage` output so the VLA runtime does not depend on how the raw
camera stream reached the host.

## Selecting transport at launch

On a single host, [rpp_host_demo.py](../../scripts/rpp_host_demo.py) defaults
all camera consumers to `shm`. When you pass `--sim-host`, it defaults all
camera consumers to `compressed` for color and `image` for depth.

You can override the transport uniformly or per node group: `tsdf`, `semantic`,
`calibration`, `compressor`, or `vla`.

```bash
# Simulator host: JPEG color and RVL depth over a wired DDS link
scripts/rpp_sim_host.sh --peer <demo-host> --interface enp45s0 --domain 47 \
  --site sites/sim-manipulation --transport compressed --compress-depth true

# Remote stack host: matching compressed color and RVL depth
scripts/rpp_host_demo.py up --sim-host --depth-compression rvl

# Override one consumer group
scripts/rpp_host_demo.py up --sim-host --transport tsdf=image
```

### Mixing local and remote consumers

The producer determines whether local shared-memory consumers and remote DDS
consumers can subscribe at the same time.

- `camera_capture_node` serves `shm` and lazy raw `sensor_msgs/msg/Image`
  concurrently. A local TSDF node can read `shm` while a remote node subscribes
  to raw `image` over DDS, or a local compressor node on the camera host can
  re-encode streams for remote `compressed` consumers.
- `sim_scene.launch.py` activates only one `camera_transport` mode per launch,
  and `rpp_render_publisher` restricts each stream to one `image_transport`
  plugin through `enable_pub_plugins`. Serving both a local `shm` consumer and a
  remote `compressed` consumer from the simulator requires switching both to a
  shared DDS transport or running a local bridge node alongside the simulator.

In `scripts/rpp_integration_tests.py`, `--depth-compression auto` checks both
`rpp-simulation` and the target peer for the ROS 2 Jazzy RVL (`RvlCodec`) plugin
in `compressed_depth_image_transport`. When both ends support RVL, the runner
enables lossless RVL depth compression automatically; otherwise depth stays
uncompressed (`sensor_msgs/Image`).

## Measured bandwidth and compute

<details>
<summary>Split-host and single-host camera pipeline diagram</summary>

```text
Simulator host (rpp-simulation)                          Demo host (Machine B / local stack)
========================================                 =================================================
render_engine_node (rpp_render_publisher)
  4x pole RGB   848x480 rgb8  @ 30 Hz
  4x pole Depth 848x480 16UC1 @ 30 Hz
  1x wrist RGB  424x240 rgb8  @ 30 Hz
        |
        +--> [transport = shm] (same host only)
        |      SHM bridges (/color/shm/*, /aligned_depth_to_color/shm/*)
        |      +--> tsdf_easd_mc_cpu, semantic_surflet_node, online_calibration
        |      +--> shm_image_compressor (back_*) & image_resize_compressor (d405)
        |             -> 320x180 PNG */color/image_raw_c/compressed -> pi05_leader_runtime (VLA)
        |
        +--> [transport = image] (uncompressed DDS)
        |      */color/image_raw, */depth/image_raw
        |      +--> tsdf_easd_mc_cpu, semantic_surflet_node, online_calibration, pi05_leader_runtime
        |
        +--> [transport = compressed] (split-host default)
               RGB:   */color/image_raw/compressed        (JPEG q=80, single plugin)
               Depth: */depth/image_raw/compressedDepth   (RVL lossless, ONLY if RVL on both ends)
                   OR */depth/image_raw                   (raw 16UC1 when RVL unavailable / disabled)
                      |
                      |  1 GbE direct link (enp45s0)
                      v
                      +--> online_calibration        (4x pole RGB JPEG)
                      +--> semantic_surflet_node     (4x pole RGB JPEG + Depth RVL or raw)
                      +--> tsdf_easd_mc_cpu          (4x pole Depth RVL or raw)
                      +--> VLA image adapters (demo host):
                             shm_image_compressor    (back_yp, back_yn JPEG -> 320x180 PNG image_raw_c)
                             image_resize_compressor (d405 JPEG             -> 320x180 PNG image_raw_c)
                                 +--> pi05_leader_runtime (VLA, local loopback)
```

</details>

### Resolutions and bandwidth (30 Hz per camera)

Measured on synthetic robotics scenes (`848x480` pole RGB and depth with +/-2 mm
sensor jitter, `424x240` wrist RGB) inside `rpp-simulation:0.1.0`:

| Stream                                | Format              | Count | Raw per frame | Raw total bandwidth     | Compressed codec | Compressed per frame | Compressed total bandwidth |
| ------------------------------------- | ------------------- | ----- | ------------- | ----------------------- | ---------------- | -------------------- | -------------------------- |
| Pole RGB (`front_*`, `back_*`)        | `848x480` `rgb8`    | 4     | 1,221 KB      | 146.5 MB/s (1,172 Mbps) | JPEG q=80        | ~35 KB (2.9%)        | 4.2 MB/s (34 Mbps)         |
| Wrist RGB (`d405`)                    | `424x240` `rgb8`    | 1     | 305 KB        | 9.2 MB/s (73 Mbps)      | JPEG q=80        | ~12 KB (3.9%)        | 0.4 MB/s (3 Mbps)          |
| Pole depth (`front_*`, `back_*`)      | `848x480` `16UC1`   | 4     | 814 KB        | 97.7 MB/s (781 Mbps)    | Raw (default)    | 814 KB (100%)        | 97.7 MB/s (781 Mbps)       |
| Pole depth (RVL enabled on both ends) | `848x480` `16UC1`   | 4     | 814 KB        | 97.7 MB/s (781 Mbps)    | RVL (lossless)   | ~179 KB (22.0%)      | 21.5 MB/s (172 Mbps)       |
| Total wire: raw RGB + raw depth       | 5 cameras           | 9     | n/a           | 253.4 MB/s (2,027 Mbps) | n/a              | n/a                  | Exceeds 1 GbE              |
| Total wire: JPEG RGB + raw depth      | 5 cameras           | 9     | n/a           | n/a                     | JPEG + raw       | n/a                  | 102.3 MB/s (818 Mbps)      |
| Total wire: JPEG RGB + RVL depth      | 5 cameras           | 9     | n/a           | n/a                     | JPEG + RVL       | n/a                  | 26.1 MB/s (209 Mbps)       |
| VLA adapters (demo-host local)        | `320x180` PNG lvl 3 | 3     | n/a           | n/a                     | PNG level 3      | ~92 to 109 KB        | 9.3 MB/s (local only)      |

### Compression and decompression compute

Single-threaded CPU cost measured in `rpp-simulation:0.1.0`
(`libcompressed_depth_image_transport` `RvlCodec` and OpenCV JPEG and PNG) across
all active streams at 30 Hz:

| Codec and stream                          | Encode (ms per frame) | Decode (ms per frame) | Total encode CPU at 30 Hz | Total decode CPU at 30 Hz (per subscriber) | Notes                                              |
| ----------------------------------------- | --------------------- | --------------------- | ------------------------- | ------------------------------------------ | -------------------------------------------------- |
| JPEG q=80: 4x pole RGB (`848x480`)        | 0.75 ms               | 0.79 ms               | ~9.0% of 1 core           | ~9.5% of 1 core                            | ~34:1 reduction; recommended over network          |
| JPEG q=80: 1x wrist RGB (`424x240`)       | 0.17 ms               | 0.20 ms               | ~0.5% of 1 core           | ~0.6% of 1 core                            | Negligible CPU; avoids 73 Mbps raw wrist stream    |
| RVL (lossless): 4x pole depth (`848x480`) | 1.02 ms               | 1.06 ms               | ~12.2% of 1 core          | ~12.7% of 1 core                           | ~4.5:1 lossless; enabled when both ends have RVL   |
| PNG level 1: 4x pole depth (`848x480`)    | 8.42 ms               | 3.28 ms               | ~101% of 1 core           | ~39.4% of 1 core                           | Unused: >8x slower than RVL for larger payloads    |
| PNG level 3: 4x pole depth (`848x480`)    | 14.23 ms              | 2.90 ms               | ~171% of 1 core           | ~34.8% of 1 core                           | Unused: consumes ~1.7 cores encoding 4x30 Hz depth |
| VLA adapters: 3x `320x180` PNG level 3    | 3.6 to 4.9 ms         | 1.08 ms               | ~36.5% of 1 core          | ~9.7% of 1 core                            | Runs on demo host (`camera-shm`, `camera-wrist`)   |

## Native buffers and native ROS 2 image transport

The current transport layer separates `rpp_camera_shm` from ROS 2
`image_transport`. Two planned changes reduce memory copies and remove per-node
transport code.

### Native buffers for shared-memory transport

`rpp_camera_shm` currently backs every ring with host-mapped Linux `memfd`
pages. That design avoids DDS serialization copies, but producers and consumers
that operate on GPU, VPU, or NPU memory still copy frames between device memory
and CPU-accessible `memfd` pages.

Extending the shared-memory descriptor and `SCM_RIGHTS` file-descriptor
handshake to carry native hardware buffers, such as Linux `dma-buf` file
descriptors with explicit format, stride, modifier, and synchronization
metadata, removes those device-to-host copies:

- Hardware camera capture pipelines and Vulkan or EGL renderers can export
  device-allocated frames into the ring without a CPU readback.
- Hardware video encoders and inference runtimes such as OpenVINO GPU and NPU
  plugins can import the same native buffer descriptor without copying pixels
  through system RAM.
- CPU-only nodes can map the buffer on demand or fall back to host-mapped
  `memfd` slots using the same ring lifecycle.

### Native ROS 2 `image_transport` publishers and subscribers

Today each consumer node implements its own three-way transport switch for
`shm`, `image`, and `compressed`, and `camera_capture_node` publishes
`rpp_camera_shm` and raw `sensor_msgs/msg/Image` outside `image_transport`.

Packaging the shared-memory and native-buffer transport as a standard ROS 2
`image_transport` plugin through `image_transport::PublisherPlugin` and
`image_transport::SubscriberPlugin`, and migrating every producer and consumer
to native `image_transport` publishers and subscribers, unifies the pipeline:

- Producers such as `camera_capture_node`, `rpp_render_publisher`, and external
  camera drivers publish through one `image_transport` interface.
- Consumers such as `tsdf_esdf_snapshot_provider`, `vision_infer_node`,
  `semantic_surflet_node`, `online_calibration_node`, `shm_image_compressor`,
  and VLA nodes subscribe through `image_transport` and select `shm`, `raw`,
  `compressed`, or `compressedDepth` through standard ROS 2 transport parameters
  instead of custom branching code.
- One producer can advertise multiple plugins on the same base topic so local
  nodes read zero-copy shared memory or native buffers while remote nodes
  receive JPEG or RVL streams, without running separate bridge processes such as
  `image_to_shm_bridge` or `sim_color_to_bgra.py`.

## Related guides

- [Dual-machine simulated demo](../testing/dual-machine-demo.md) walks through
  running split-host simulation over compressed DDS.
- [Integration tests](../testing/integration-tests.md) exercises `shm`, `image`,
  and `compressed` transports automatically across single-host and split-host
  runs.
- [Workspace layout](workspace-layout.md) shows where `camera-shm`,
  `render-publisher`, and `rpp-camera-capture` live in the monorepo.
- [CLI and runtime reference](../deployment/cli-and-runtime-reference.md)
  describes site camera bundles, `/run/rpp/camera_shm` mounts, and runtime
  services.
