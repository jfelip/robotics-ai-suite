# Release Notes: Robotics AI Suite 2026.3

**Release Date**: December 3, 2026

## Autonomous Mobile Robot

**New**:

- **Wandering modular architecture & sensor fusion**:
  - Added `adbscan-sensor-fusion` (`0.1.0-1`) with a point-cloud fusion node and sensor configurations (ROS 2 Humble and Jazzy).
  - Added `nav2-adbscan-layer` (`0.1.0-1`) providing an ADBSCAN Nav2 costmap plugin and obstacle markers (ROS 2 Humble and Jazzy).
  - Added `wandering-bringup` (`0.2.0-2`) consolidating Gazebo simulation and Clearpath Robotics Jackal bringup under Wandering.
  - Added `wandering-app` (`2.4.0-1`) as the dedicated Wandering application package and promoted `wandering` (`2.4.0-1`) to the top-level Wandering metapackage, replacing legacy per-platform Wandering tutorial packages (`wandering-aaeon-tutorial`, `wandering-gazebo-tutorial`, `wandering-irobot-tutorial`, `wandering-jackal-tutorial`, `wandering-tutorials`).
- **ADBSCAN core library & obstacle interfaces**:
  - Added `adbscan-core` (`0.1.0-2`), extracting a shared, reusable clustering library package for ROS 2 Humble and Jazzy.
  - Added `nav2-dynamic-msgs` (`0.0.1-1`) for obstacle message interfaces alongside ADBSCAN (ROS 2 Humble, Jazzy, and Lyrical).
  - Removed legacy standalone ADBSCAN tutorial wrapper packages (`aaeon-adbscan-tutorial`, `follow-me-tutorial`, `follow-me-tutorial-w-gesture`).
- **OpenVINO™ YOLO26 pipelines**: Added `openvino-yolo26` (`2.3-2`), a metapackage for the Ultralytics YOLO26 pipelines of the ROS 2 OpenVINO™ toolkit (`openvino-node` `>= 2026.5.0`, `object-msgs` `>= 0.5.0`) on ROS 2 Humble, Jazzy, and Lyrical. Supports object detection, instance segmentation, keypoint detection, oriented bounding boxes, classification, semantic segmentation, and depth estimation on a USB camera input, with model export through `setup_models.sh`/`export_yolo26.sh`. See the [OpenVINO™ YOLO26 Tutorial](../ai_resources/openvino/reference_applications/yolo26_openvino_tutorial.md).
- **Initial ROS 2 Lyrical Luth (Ubuntu 26.04 LTS, Resolute) support**: Added `ros-lyrical-benchmark-framework` (`0.2.6-12`) and `ros-lyrical-nav2-dynamic-msgs` (`0.0.1-1`), with `ros-kpi` build and environment setup scripts updated to detect and source `/opt/ros/lyrical`.
- **Canonical Workshop environments**: Added Canonical Workshop configurations, SDK hooks, and validation guides for AMR components (`adbscan`, `collaborative-slam`, `fast-mapping`, `groundfloor`, `its-planner`, `multicam-demo`, `object-detection`, `ros-kpi`, `wandering`, `realsense`, and `ros1-bridge`).
- **Installer**: Added an RT-Linux installation option to the Robotics AI Suite installer.

**Improved**:

- **`ros-kpi` (`benchmark-framework` `0.2.6` → `0.2.6-12`)**:
  - Added the `wandering_jackal` physical hardware benchmark scenario for Clearpath Robotics Jackal (J100) with the AAEON UP Nexus WCL Edge onboard compute board, including MCU/motor power-monitoring guidance (`JACKAL_POWER_MONITORING.md`), Makefile targets, and scoped cleanup sweeps that preserve Clearpath base services.
  - Added opt-in remote-launch benchmarking over SSH (`--remote-ip` / `--remote-user` and `remote:` YAML config) with automatic Fast DDS unicast peer discovery (`fastdds_peers.py`), `ROS_DOMAIN_ID` auto-detection, remote CPU/memory probing, and Intel `xe` DRM GPU sysfs monitoring support (`tile*/gt*/gtidle`, `freq0`).
  - Added per-core CPU hot-spotting stacked by ROS 2 node (`visualize_resources.py --core-nodes`) and automatic latency-spike correlation with top CPU consumers in Level 1 KPI output (`analyze_trigger_latency.py --max-latency-spikes`).
  - Updated `wandering` and `adbscan` benchmark profiles to use `wandering_bringup` headless simulation and direct `ros2 bag play` + `adbscan_sub` launch, respectively; added `python3-jsonschema` and `python3-openpyxl` runtime dependencies and an installed-package `test-e2e` target.
- **Object Detection & Segmentation tutorials (`object-detection-tutorial` `2.3-4`/`2.3-5`, `segmentation-realsense-tutorial` `2.3-4`/`2.3-5`)**:
  - Added a `headless` launch argument (default `auto` when no display is available) that skips RViz, drops the RViz pipeline output that aborted `openvino_node`, and prints detections to the terminal.
  - Changed default inference device selection to `device:=AUTO` (GPU when available, otherwise CPU), registered the `device` launch argument by name, and added graceful shutdown with a list of available OpenVINO™ devices if the selected device is unavailable.
- **RealSense tutorial (`realsense2-tutorial-demo` `2.3-5` – `2.3-7`)**: Added a `camera_type` launch argument (`usb`/`gmsl`) with a `find_cameras.sh` detection helper replacing `use_sub_camera`, and explicitly set color and depth profiles for the D457 GMSL branch to prevent invalid-resolution fallbacks.
- **Unified workspace & CMake/CPack Debian packaging**:
  - Migrated Debian packaging from legacy `debhelper` (`debian/control`, `rules`, `compat`) to native CMake/CPack in a unified `src/` workspace layout across `adbscan`, `collaborative-slam`, `groundfloor`, `its-planner`, `multicam-demo`, `object-detection`, `ros-kpi`, and `simulations`.
  - Dropped build-only `ament` tooling (`ament-cmake`, `ament-lint-auto`, `ament-lint-common`) from runtime dependencies in `pointcloud-groundfloor-segmentation` (`2.4-1`).

**Fixed**:

- **`realsense2-tutorial-demo` (`2.3-5`)**: Added `image_transport_overrides.yaml` to restrict raw image topics to compatible color/depth transports, preventing `realsense2_camera_node` from attaching color compressors to depth topics (and vice versa), which previously caused continuous conversion errors and visible camera stream stutter.
- **`wandering-bringup` (`0.2.0-2`)**: Updated `wait_for_slam_map` readiness probe to use `transient_local` and `reliable` QoS and removed a duplicate `slam_toolbox_nav2` launch action in `wandering_sim.launch.py`.
- **`simulations` (`picknplace`, `picknplace-simulation`, `robot-config`, `robot-config-plugins`, `rvc`, `rvc-simulation`, `realsense2-tutorial-demo`, `turtlesim-tutorial-demo`)**: Set `CMAKE_INSTALL_PREFIX` to `/opt/ros/<distro>` during Debian packaging so `.dsv` environment hooks (such as `CYCLONEDDS_URI`) resolve to the installed ROS prefix; guarded optional `gazebo_msgs` imports in `robot_config.utils` for Gazebo Harmonic deployments.
- **`ros-kpi` (`0.2.6-1` – `0.2.6-11`)**: Fixed thread-mode CPU attribution in `aggregate_core_by_node()` via `tgid`, fixed a `ros2_graph_monitor.py` startup race that silently produced an empty `graph_timing.csv`, fixed file-handle leaks in GPU/NPU resource monitoring, fixed `CONF_LAUNCH_CMD` quoting and `/opt/ros/*/lib/` cleanup sweeps in `benchmark_runner.sh`, and increased `realsense2_tutorial` `init_sleep` to 20 s for USB camera detection.

## Humanoid Toolkit

**New**:

- **6D Object Pose Estimation: GDRNPP (OpenVINO™ Toolkit)** — Added `gdrnpp-ov`, an OpenVINO™-accelerated 6D object pose estimation pipeline combining YOLOX object detection with GDRN pose estimation on Intel CPUs and GPUs (`AUTO` device selection). Supports direct regression, PnP RANSAC, optional depth-based translation refinement (`CppEGLRenderer`), BOP evaluation, per-stage profiling, and a lightweight deployment environment without PyTorch, `torchvision`, `mmcv`, or `detectron2`.

**Improved**:

- **GR00T N1.7 (`gr00t-n1d7-ov`)** — Updated the single-OV server path to read `llm_static_seq_len` from export metadata and pad `input_ids`, `attention_mask`, and `position_ids` to the static sequence length.
- **Platform & Sensor Documentation** — Updated Humanoid validated hardware listings for Intel® Core™ Ultra Series 2 and Series 3 Processors and expanded GMSL camera SSDT configuration documentation.


:::{toctree}
:hidden:

Release Notes 2026.2 <./release-notes/release-2026.2.md>
Release Notes 2026.1 <./release-notes/release-2026.1.md>
Release Notes 2026.0 <./release-notes/release-2026.0.md>
Release Notes 25.36 <./release-notes/release-25.36.md>
Release Notes 25.15 <./release-notes/release-25.15.md>

:::
