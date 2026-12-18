<!-- Copyright (c) 2026 Intel Corporation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Architecture

## Modules

| Module                    | Library | Responsibility                                                                                                 |
| ------------------------- | ------- | -------------------------------------------------------------------------------------------------------------- |
| `configuration`           | core    | Reads a schema 2 YAML file, rejects unknown keys and validates every value.                                    |
| `apriltag_detector`       | core    | Detects the configured tags with the AprilRobotics library, estimates their poses and filters them by quality. |
| `input_contract`          | core    | Checks that an image and its CameraInfo form one consistent stream and counts geometry changes.                |
| `pose_fusion`             | core    | Bounded per-tag window; fuses its poses after outlier rejection and reports their spread.                      |
| `calibration_state`       | core    | Per-camera calibrating/monitoring state machine: tag choice, drift counting, recalibration.                    |
| `calibration_store`       | core    | Atomic revision files, bounded history and recovery.                                                           |
| `transform_math`          | core    | Composition of `T_base_link` and pose differences.                                                             |
| `camera_pipeline`         | node    | Per-camera input buffer, frame processing, fusion windows and state.                                           |
| `online_calibration_node` | node    | Subscriptions, timer, publishers, service, TF lookups and persistence calls.                                   |
| `status_reporter`         | node    | Diagnostic status of a camera.                                                                                 |
| `debug_image_overlay`     | node    | Overlay image: detections, detection table and fusion table.                                                   |
| `ros_conversions`         | node    | Conversions between ROS messages, OpenCV and Eigen, and SHM slots to images.                                   |

The core library does not depend on ROS. The node is the only ROS executable.

## Data flow

```mermaid
flowchart LR
  IMG[Image or SHM slot] --> IN[CameraInput]
  INFO[CameraInfo] --> IN
  IN -->|timer| CHECK[Input contract]
  CHECK --> DET[AprilTag detector]
  DET --> OBS[/Observation TF/]
  DET -->|calibrating| WIN[Fusion windows]
  WIN --> GATE{Stability gates}
  GATE -->|best tag| ACC[Accepted pose]
  DET -->|monitoring| DRIFT{Drift check}
  DRIFT -->|N drifted checks| WIN
  ACC --> TF[/Accepted TF/]
  ACC --> STORE[(Revision files)]
  TFL[link -> optical TF] --> GATE
  TFL --> DRIFT
```

Subscriptions only store the newest image and the recent CameraInfo messages of each
camera. A wall timer at `calibration_rate_hz` takes the newest image of each camera that is
due, pairs it with the CameraInfo closest to its stamp and processes it. Frames that arrive
between two processed frames are dropped, so the processing load is bounded by the
configured rates, not by the camera frame rate. The node runs on a single-threaded
executor.

## Calibration state machine

```mermaid
stateDiagram-v2
  [*] --> Calibrating
  Calibrating --> Monitoring: a fused tag passes the gates (publish, store)
  Calibrating --> Monitoring: estimate within drift of the accepted pose (keep it)
  Monitoring --> Monitoring: consistent check or no usable tag
  Monitoring --> Calibrating: drift_check_count drifted checks in a row
  Monitoring --> Calibrating: image or CameraInfo geometry changed
  [*] --> Monitoring: revision restored from disk
```

The accepted pose survives a recalibration: it is published until a different pose is
accepted. Rejected input, missing tags and missing TF never change an accepted pose.

## Transform ownership

| Transform                                         | Owner                                                         |
| ------------------------------------------------- | ------------------------------------------------------------- |
| `link_frame -> optical_frame`                     | Camera driver or robot description.                           |
| `base_frame_id -> link_frame`                     | This node, on `tf_policy.accepted_topic`.                     |
| `optical_frame -> tag_<family>_<id>_obs_<camera>` | This node, on `tf_policy.observation_topic`; diagnostic only. |
| Tag poses in `base_frame_id`                      | Configuration (`tags[].pose_in_base`).                        |

The accepted transform of a camera is

```text
T_base_link = T_base_tag * inverse(T_optical_tag) * inverse(T_link_optical)
```

where `T_optical_tag` is the fused (calibrating) or single-frame (monitoring) tag pose.
