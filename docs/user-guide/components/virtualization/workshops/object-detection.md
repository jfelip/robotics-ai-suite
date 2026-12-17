{/* Copyright (C) 2026 Intel Corporation

SPDX-License-Identifier: Apache-2.0 */}

# Object Detection Workshop

This tutorial runs the [OpenVINO™ object detection tutorial](../../../ai_resources/openvino/reference_applications/object_detection_tutorial.md) in a workshop, with inference on the CPU, Intel® GPU and Intel® NPU. The workshop installs the full Robotics AI Suite with the official robotics-installer, plus `ros-${ROS_DISTRO}-object-detection-tutorial`.

You will:

1. Launch the workshop and connect the NPU and the desktop.
2. Compare inference latency on the CPU, GPU and NPU.
3. Watch detections in RViz on each device.

## Prerequisites

- A host set up as described in [Getting Started](getting-started.md).
- A local desktop session for the RViz steps.

## Launch the workshop

1. Go to the workshop directory and launch it. The first launch takes 10 to 30 minutes:

   ```bash
   cd src/components/object-detection/workshop
   workshop launch object-detection
   ```

2. Connect the NPU and the desktop. Neither connects automatically:

   ```bash
   workshop connect object-detection/robotics-ai-suite:npu :custom-device
   workshop connect object-detection/robotics-ai-suite:desktop
   ```

## Measure inference latency

Run OpenVINO™ `benchmark_app` with a static-shape Intel® model (`face-detection-adas-0001`, FP16) on each device:

```bash
workshop run object-detection benchmark
```

On an Intel® Core™ Ultra X7 358H processor with OpenVINO™ 2026.5.0, median latency is about 5.7 ms on the CPU, 1.1 ms on the GPU and 5.0 ms on the NPU. The action also reports NPU busy time.

To measure the rate of the full `ssdlite_mobilenet_v2` ROS 2 detection pipeline without opening a window, run:

```bash
workshop run object-detection benchmark-ros
```

On Jazzy with `ros-jazzy-openvino-wrapper-lib` 2026.5.0-1, the pipeline publishes detections on all three devices out of the box (about 115 Hz on the CPU, 125 Hz on the GPU and 137 Hz on the NPU).

## View detections in RViz

Run the tutorial on one device at a time:

```bash
workshop run object-detection ros-object-detection-gpu
```

RViz opens and shows the detections. Press Ctrl+C in the terminal to stop it, then try `ros-object-detection-cpu` or `ros-object-detection-npu`.

## Actions

| Action | Description |
|---|---|
| `ros-object-detection-cpu`, `-gpu`, `-npu` | The tutorial launch with RViz, on the selected device |
| `benchmark` | `benchmark_app` latency (`face-detection-adas-0001`, FP16) on the CPU, GPU and NPU, plus NPU busy time |
| `benchmark-ros` | Headless `ssdlite_mobilenet_v2` detection pipeline rate on the CPU, GPU and NPU |

## Performance compared with the host

The same `benchmark_app` run (latency hint, 10 s) on the host and in this workshop, alternated three times per device, gave 98% (CPU), 101% (GPU) and 101% (NPU) of the host's throughput. The differences are within run-to-run variation: running in a workshop adds no measurable inference overhead.

## Humble

Use `object-detection-humble` in every command. `benchmark-ros` and the RViz tutorial actions work on the CPU and GPU. The NPU and Python `benchmark_app` (`benchmark`) do not work on Humble; see [Known issues on Humble](ros-distros.md#known-issues-on-humble).

## Known issues

- **NPU SSD detections (fixed in 2026.5.0).** Earlier `ros-jazzy-openvino-wrapper-lib` 2025.3 packages needed a local rebuild (`build-npu-fix`) to publish detections on the NPU. `ros-jazzy-openvino-wrapper-lib` 2026.5.0-1 fixes this out of the box: it reshapes the TensorFlow SSD model to `[1,300,300,3]`, strips the identity resize loop, and runs the backbone on the NPU with TensorFlow post-processing on the CPU (`HETERO:NPU,CPU`). No overlay or patch is needed.
- **`benchmark_app` and the TensorFlow SSD model.** In `ros-*-openvino-node` 2026.5.0, `setup_models.sh` exports `ssdlite_mobilenet_v2` directly from TensorFlow with dynamic input and NMS output shapes. The ROS 2 wrapper handles that partitioning automatically, while standalone `benchmark_app` cannot compile the dynamic NMS subgraph on the NPU, so `benchmark` uses the static-shape `face-detection-adas-0001` model instead.
- **OpenCL GPU runtime.** `ros-*-openvino-node` 2026.5.0-1 no longer declares `intel-opencl-icd` as a dependency and `robotics-installer` v2026.3.26 installs Level Zero drivers only. The `robotics-ai-suite` workshop SDK installs `intel-opencl-icd` automatically so OpenVINO™ GPU inference works out of the box.

## Source

The definitions and package list are in [`src/components/object-detection/workshop/`](https://github.com/open-edge-platform/robotics-ai-suite/tree/main/src/components/object-detection/workshop).
