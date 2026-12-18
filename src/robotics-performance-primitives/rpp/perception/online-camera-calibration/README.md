<!-- Copyright (c) 2026 Intel Corporation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Online camera calibration

ROS 2 (Jazzy) package that calibrates the extrinsics of one or more cameras online against
AprilTags fixed at known poses. For each camera it detects the configured tags, fuses the
tag poses over a sliding window, and once the fused pose is stable publishes the camera
transform `base_frame_id -> link_frame` (latched, on `/tf_static` by default). It then
monitors the accepted transform at a low rate and calibrates the camera again when it
moves.

The node only consumes camera images. It does not start, stop or configure camera drivers,
and it never moves the robot.

- Maintainer: David I. Gonzalez Aguirre (david.i.gonzalez.aguirre@intel.com)
- License: Apache-2.0. See [LICENSE](LICENSE) and [NOTICE](NOTICE).
- ROS 2 distribution: Jazzy (Ubuntu 24.04)
- Dependencies, with versions and licenses: [DEPENDENCIES.md](DEPENDENCIES.md)

## Contents

| Path                                              | Purpose                                                                                                                                                                           |
| ------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `src/node/`                                       | The `online_camera_calibration_node` executable: ROS interfaces, per-camera pipeline, diagnostics and debug overlay.                                                              |
| `include/online_camera_calibration/`, `src/*.cpp` | The `online_camera_calibration_core` library: AprilTag detection, configuration, input checks, pose fusion, calibration state and calibration storage. It does not depend on ROS. |
| `launch/online_camera_calibration.launch.py`      | Starts the node with a configuration file.                                                                                                                                        |
| `launch/online_camera_calibration_view.launch.py` | Opens RViz with the transforms, the reference tags and one overlay per camera.                                                                                                    |
| `config/online_camera_calibration.yaml`           | Robot-neutral template; documents every configuration key.                                                                                                                        |
| `config/online_camera_calibration_sim.yaml`       | Configuration of the simulated Panda UMI pole-camera scene.                                                                                                                       |
| `config/online_camera_calibration.rviz`           | RViz template of the view launch.                                                                                                                                                 |
| `docs/ARCHITECTURE.md`                            | Modules, data flow and calibration state machine.                                                                                                                                 |

## Build

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone <repository-url> online-camera-calibration
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
source /opt/ros/jazzy/setup.bash
colcon build --packages-select online_camera_calibration --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## Run

Copy `config/online_camera_calibration.yaml`, replace the base frame, the cameras and the
tags with the values of your rig, and start the node with it:

```bash
ros2 launch online_camera_calibration online_camera_calibration.launch.py \
  config:=/path/to/my_rig.yaml
```

| Launch argument | Default                | Meaning                                         |
| --------------- | ---------------------- | ----------------------------------------------- |
| `config`        | the installed template | Calibration YAML file (configuration schema 2). |
| `use_sim_time`  | `false`                | Use `/clock` as the ROS time source.            |

The view is optional and runs separately:

```bash
ros2 launch online_camera_calibration online_camera_calibration_view.launch.py \
  config:=/path/to/my_rig.yaml
```

Requirements on the inputs:

- Each camera publishes `sensor_msgs/Image` and `sensor_msgs/CameraInfo` of the same stream,
  both with `optical_frame` as `frame_id`. With `input_policy.image_transport: shm`, the
  image comes from the shared-memory stream of the camera instead (see
  [Input transport](#input-transport)).
- The camera driver publishes the transform `link_frame -> optical_frame`.
- The node runs in the same `ROS_DOMAIN_ID` as the cameras.
- The tags are rigidly fixed and their size and pose in `base_frame_id` are measured. A wrong
  size or pose gives a calibration that is stable but wrong. Check a calibration
  independently before using it for motion-critical work.

## How the calibration works

Each camera has two modes.

**Calibrating.** Frames are processed at `processing_policy.calibration_rate_hz`. Each frame
goes through the input checks (encoding, frames, matching dimensions, timestamps) and the
AprilTag detector. Every detected tag pose with a reprojection error within
`quality_policy.maximum_reprojection_rms_px` enters the fusion window of that tag. A window
fuses its poses after outlier rejection. A tag is a candidate when its window holds
`stability_policy.minimum_valid_samples` samples and all inliers lie within the translation
and rotation spread limits. The candidate with the lowest fused reprojection error is
accepted: the camera pose `T_base_link = T_base_tag * inverse(T_optical_tag) *
inverse(T_link_optical)` is published, stored when persistence is enabled, and the camera
switches to monitoring.

**Monitoring.** One frame per camera is checked every 1 / `processing_policy.monitoring_rate_hz`
seconds. The camera pose implied by the best tag of that frame is compared with the
accepted pose. After `monitoring_policy.drift_check_count` checks in a row that differ by at
least `drift_translation_m` or `drift_rotation_rad`, the camera calibrates again with empty
windows. A check without a usable tag neither counts nor resets the sequence. During the
new calibration the previous transform stays published. If the new estimate is within the
drift thresholds of it, the previous transform is kept; otherwise the new one replaces it.

A change of the image or CameraInfo geometry (size, encoding, intrinsics) empties the
windows and restarts the calibration of that camera.

## Configuration

The node reads one YAML file, configuration schema 2. The template
[`config/online_camera_calibration.yaml`](config/online_camera_calibration.yaml) lists every
key with its default and range. Every policy section is optional. Unknown keys are rejected,
so a misspelled key stops the node at startup with a message that names it.

| Section             | Keys                                                                                                                                            |
| ------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------- |
| root                | `schema_version` (2), `base_frame_id`                                                                                                           |
| `processing_policy` | `calibration_rate_hz`, `monitoring_rate_hz`                                                                                                     |
| `monitoring_policy` | `drift_translation_m`, `drift_rotation_rad`, `drift_check_count`                                                                                |
| `fusion_policy`     | `window_capacity`, `window_duration_s`, `minimum_inliers`, `outlier_percentile`                                                                 |
| `quality_policy`    | `minimum_pixel_area`, `maximum_reprojection_rms_px`, `minimum_decision_margin`                                                                  |
| `apriltag_policy`   | `family`, `decimate`, `blur`, `threads`, `refine_edges`, `pose_iterations`, `minimum_span_px`, `max_hamming`, `undistort`                       |
| `input_policy`      | `dead_stream_timeout_s`, `image_transport`                                                                                                      |
| `stability_policy`  | `minimum_valid_samples`, `maximum_translation_spread_m`, `maximum_rotation_spread_rad`                                                          |
| `persistence`       | `enabled`, `output_directory`, `translation_change_threshold_m`, `rotation_change_threshold_rad`, `history_limit`                               |
| `tf_policy`         | `observation_enabled`, `observation_topic`, `observation_child_template`, `observation_rate_hz`, `accepted_enabled`, `accepted_topic`           |
| `overlay`           | `enabled`, `rate_hz`, `scale_factor`, `topic_prefix`                                                                                            |
| `cameras[]`         | `name`, `serial_number` (optional), `enabled`, `color_topic`, `color_info_topic`, `optical_frame`, `link_frame`, `expected_encoding` (optional) |
| `tags[]`            | `id`, `size_m`, `pose_in_base` (`translation_m`, `quaternion_xyzw`)                                                                             |

At least one enabled camera and one tag are required. All tags use the family of
`apriltag_policy.family`. `stability_policy.minimum_valid_samples` must fit in a fusion
window: at most `window_capacity` and at most the frames `window_duration_s` spans at
`calibration_rate_hz`. Translations are in meters, angles in radians, and quaternions are
`[x, y, z, w]`.

### Input transport

`input_policy.image_transport` selects where each camera gets its frames: `image` (default)
or `shm`. Both run the same calibration.

| Value   | Frames of each camera                                                           |
| ------- | ------------------------------------------------------------------------------- |
| `image` | `sensor_msgs/Image` on `color_topic`. Works across hosts.                       |
| `shm`   | `rpp_camera_shm` stream `<base>/shm/region` and `<base>/shm/frame`. Host-local. |

`<base>` is `color_topic` without a trailing `/image_raw`. For `/camera/color/image_raw`,
`shm` reads `/camera/color/shm/region` and `/camera/color/shm/frame`, which the simulator bridge
and `rpp_camera_capture` publish. The node copies each slot into an image with the slot's encoding,
and it keeps the slot's channel order. Set `expected_encoding` to the encoding of the stream.
Supported slot formats are `bgra8`, `bgr8`, `rgb8` and `mono8` (the SHM name `Y8`). Other
formats, such as `rgba8`, NV12 and YUYV, are rejected with a warning. In `shm` mode the node
subscribes to the SHM topics instead of the image topics. Both modes subscribe to
`color_info_topic`. The package depends on `rpp_camera_shm` at build time in both modes.

### Migrating from schema 1

| Schema 1                                                                                                                                                                           | Schema 2                                                                |
| ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------- |
| `deployment.instance_id`, camera `display_name`, `short_name`, `color_rgb`, tag `frame_id`, `quality_policy.minimum_inlier_ratio`, `appearance.mode`, `persistence.events_enabled` | Removed: they had no effect.                                            |
| camera `enabled` and `calibration.enabled`                                                                                                                                         | camera `enabled`                                                        |
| tag `family`                                                                                                                                                                       | `apriltag_policy.family`                                                |
| `tf_policy.accepted_child_frame`                                                                                                                                                   | Removed: the accepted child frame is the camera `link_frame`.           |
| `tf_policy.publish_observation_rate_hz`                                                                                                                                            | `tf_policy.observation_rate_hz`                                         |
| `stability_policy.drift_enter_translation_m`, `drift_enter_rotation_deg`                                                                                                           | `monitoring_policy.drift_translation_m`, `drift_rotation_rad` (radians) |
| `stability_policy.tag_switch_quality_margin`, `tag_switch_dwell_s`                                                                                                                 | Removed: the best tag is chosen when a calibration is accepted.         |
| `appearance.enabled`, `publish_overlay`, `overlay_rate_hz`, `overlay_scale_factor`, `overlay_topic_prefix`                                                                         | `overlay.enabled`, `rate_hz`, `scale_factor`, `topic_prefix`            |
| `appearance.styling`                                                                                                                                                               | Removed: the overlay uses a fixed style.                                |

## Interfaces

The node is named `online_camera_calibration`. It runs on a single-threaded executor.

### Parameters

| Parameter      | Type   | Meaning                                      |
| -------------- | ------ | -------------------------------------------- |
| `config`       | string | Path of the calibration YAML file. Required. |
| `use_sim_time` | bool   | Standard ROS time source parameter.          |

### Subscriptions

| Topic                               | Type                                     | Meaning                                       |
| ----------------------------------- | ---------------------------------------- | --------------------------------------------- |
| `<color_topic>` of each camera      | `sensor_msgs/msg/Image`                  | Camera image (sensor data QoS), `image` mode. |
| `<base>/shm/region` of each camera  | `rpp_camera_msgs/msg/SharedMemoryRegion` | Stream descriptor (latched), `shm` mode.      |
| `<base>/shm/frame` of each camera   | `rpp_camera_msgs/msg/SharedMemoryFrame`  | Slot of each frame, `shm` mode.               |
| `<color_info_topic>` of each camera | `sensor_msgs/msg/CameraInfo`             | Intrinsics of the image (sensor data QoS).    |
| `/tf`, `/tf_static`                 | `tf2_msgs/msg/TFMessage`                 | `link_frame -> optical_frame` of each camera. |

### Publications

| Topic                                     | Type                                  | Meaning                                                                                                                                          |
| ----------------------------------------- | ------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------ |
| `tf_policy.accepted_topic` (`/tf_static`) | `tf2_msgs/msg/TFMessage`              | Accepted `base_frame_id -> link_frame` of every calibrated camera. Reliable, transient local.                                                    |
| `tf_policy.observation_topic` (`/tf`)     | `tf2_msgs/msg/TFMessage`              | `optical_frame -> tag_<family>_<id>_obs_<camera>` for each usable detection. Diagnostic only.                                                    |
| `~/status`                                | `diagnostic_msgs/msg/DiagnosticArray` | One status per camera. Published at the calibration rate while a camera calibrates, at the monitoring rate otherwise, and on every state change. |
| `~/reference_tags`                        | `visualization_msgs/msg/MarkerArray`  | The configured tags in `base_frame_id`. Transient local.                                                                                         |
| `<overlay.topic_prefix>/<camera>`         | `sensor_msgs/msg/Image`               | Debug overlay, rendered only while it has subscribers.                                                                                           |

### Services

| Service         | Type                   | Meaning                                                                                                                          |
| --------------- | ---------------------- | -------------------------------------------------------------------------------------------------------------------------------- |
| `~/set_enabled` | `std_srvs/srv/SetBool` | `false` stops image processing and discards incoming images; accepted transforms stay published. `true` resumes with new images. |

## Diagnostics

Each camera reports a status named `online_camera_calibration/<camera>`. The `hardware_id` is
its `serial_number`. The message is one of:

| State                | Level | Meaning                                                                                           |
| -------------------- | ----- | ------------------------------------------------------------------------------------------------- |
| `WAITING_FOR_INPUT`  | WARN  | No image received yet.                                                                            |
| `IMAGE_STREAM_STALE` | WARN  | No image for `input_policy.dead_stream_timeout_s`.                                                |
| `INPUT_REJECTED`     | ERROR | The image or CameraInfo failed the input checks; `last_error` names the check.                    |
| `PROCESSING_ERROR`   | ERROR | The frame could not be processed; `last_error` has the reason.                                    |
| `NO_TAGS`            | WARN  | No configured tag passed detection and quality filtering.                                         |
| `DETECTING`          | WARN  | Tags are detected and the windows are filling.                                                    |
| `ACCEPTED`           | OK    | A calibration is accepted; the camera is monitored, or recalibrated when `mode` is `calibrating`. |
| `DISABLED`           | WARN  | Processing is turned off with `~/set_enabled`.                                                    |

Input problems take precedence over `ACCEPTED`: a calibrated camera whose stream stops
reports `IMAGE_STREAM_STALE`, while its transform stays published and `accepted_tag_id`
remains in the values.

| Value                                                                | Meaning                                                                                                      |
| -------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------ |
| `processing_enabled`                                                 | `true` or `false`.                                                                                           |
| `mode`                                                               | `calibrating` or `monitoring`.                                                                               |
| `drifted_checks`                                                     | Drifted monitoring checks in a row.                                                                          |
| `accepted_tag_id`                                                    | Tag of the accepted calibration, when there is one.                                                          |
| `last_error`                                                         | Last input rejection or processing error.                                                                    |
| `detected_tags`                                                      | Tags detected in the last processed frame.                                                                   |
| `input_fps`                                                          | Smoothed image rate of the camera.                                                                           |
| `detector_runtime_ms`, `processing_runtime_ms`, `overlay_runtime_ms` | Duration of the last detection, frame processing and overlay rendering.                                      |
| `best_decision_margin`, `best_pose_error_px`                         | Best decision margin and reprojection error of the last frame.                                               |
| `tag_<id>_samples`                                                   | Samples in the fusion window over `minimum_valid_samples`.                                                   |
| `tag_<id>_fused_*`, `tag_<id>_translation_*`, `tag_<id>_rotation_*`  | Fused pose (camera optical frame), RMS, inliers and the mean, p95, p99 and maximum deviation of the inliers. |
| `persistence_revision`                                               | Last stored revision of the camera.                                                                          |

```bash
ros2 topic echo /online_camera_calibration/status --once
```

## Persistence

With `persistence.enabled: true` the node writes each accepted calibration that differs from
the last stored one by at least the change thresholds to
`<output_directory>/<camera>_revision_<n>.yaml`. It writes and flushes a temporary file and
then renames it, so a revision is never partially written. A new revision is numbered after
every revision file in the directory, and the newest `history_limit` files are kept.
At startup the newest revision that matches `base_frame_id`, the camera `link_frame` and a
configured tag is published and monitored; invalid files are skipped with a warning.

## Using the core library

The package exports `online_camera_calibration::online_camera_calibration_core`:

```cmake
find_package(online_camera_calibration REQUIRED)
target_link_libraries(my_target online_camera_calibration::online_camera_calibration_core)
```

```cpp
#include <online_camera_calibration/configuration.hpp>
#include <online_camera_calibration/apriltag_detector.hpp>

const auto config = online_camera_calibration::load_configuration("my_rig.yaml");
```

The headers in `include/online_camera_calibration/` document the API: `load_configuration`,
`AprilTagDetector`, `CameraInputContract`, `PoseFusionWindow`, `CalibrationState`,
`CalibrationStore` and the transform helpers.

## Troubleshooting

| Symptom                                  | Check                                                                                                                                                                                 |
| ---------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `WAITING_FOR_INPUT` with cameras running | `ROS_DOMAIN_ID`, the image or `shm` topic names and the camera QoS.                                                                                                                  |
| `INPUT_REJECTED`                         | `last_error`: encoding not in `expected_encoding`, `frame_id` not `optical_frame`, image and CameraInfo sizes differ, or stale or out-of-order stamps.                                |
| `NO_TAGS`                                | Tag family and IDs, lighting and focus, `minimum_span_px`, `minimum_decision_margin` and `minimum_pixel_area`.                                                                        |
| `DETECTING` that never accepts           | `tag_<id>_samples` and the spreads: the fixture or the camera moves, or the spread limits are too strict for the camera. The log warns when `link_frame -> optical_frame` is missing. |
| Frequent recalibrations                  | Single-frame noise above the drift thresholds: raise `drift_translation_m`, `drift_rotation_rad` or `drift_check_count`.                                                              |
| The node exits at startup                | The FATAL log line names the configuration key that is missing, unknown or invalid.                                                                                                   |

## Developing

Follow the RPP coding guidelines: ROS 2 C++ style with the repository `.clang-format`, an SPDX
header in every file, and cyclomatic complexity of at most 15 per function. The C++ sources
pass `ament_clang_format`, the launch files `ament_flake8` and `ament_pep257`, and
`package.xml` and `CMakeLists.txt` pass `ament_xmllint` and `ament_lint_cmake`.
