<!--
Copyright (C) 2026 Intel Corporation

SPDX-License-Identifier: Apache-2.0
-->

# object-detection

The full Robotics AI Suite, installed with the official installer, plus the OpenVINO object detection tutorial on CPU, GPU and NPU.

- Definitions: [object-detection.yaml](.workshop/object-detection.yaml) (Jazzy), [object-detection-humble.yaml](.workshop/object-detection-humble.yaml) (Humble)
- Packages: [apt-packages.txt](apt-packages.txt) (`ros-${ROS_DISTRO}-object-detection-tutorial`)

## Get started with Workshop

Requires the [prerequisites](../../../workshops/docs/getting-started.md#prerequisites).

```bash
cd src/components/object-detection/workshop
workshop launch object-detection            # Jazzy; first launch 10-30 min
workshop connect object-detection/robotics-ai-suite:npu :custom-device
workshop connect object-detection/robotics-ai-suite:desktop   # for the viewer; needs a local X/Wayland session
workshop run object-detection ros-object-detection-gpu
```

For Humble, use `object-detection-humble` in every command.

## Actions

| Action | Description |
| --- | --- |
| `ros-object-detection-cpu` / `-gpu` / `-npu` | Tutorial launch with RViz on the selected device |
| `benchmark` | `benchmark_app` latency (`face-detection-adas-0001`, FP16) on CPU, GPU and NPU, plus NPU busy time |
| `benchmark-ros` | Headless `ssdlite_mobilenet_v2` detection pipeline rate on CPU, GPU and NPU |

## Results

On Panther Lake (Core Ultra X7 358H) with OpenVINO 2026.5.0:

- `benchmark` (`face-detection-adas-0001`, FP16, latency hint): median latency 5.68 ms on CPU, 1.06 ms on GPU, and 4.98 ms on NPU.
- `benchmark-ros` (`ssdlite_mobilenet_v2`, `ros-jazzy-openvino-wrapper-lib` 2026.5.0-1): about 115 Hz on CPU, 125 Hz on GPU, and 137 Hz on NPU, all publishing detections out of the box.

**Container overhead:** the same `benchmark_app` run (latency hint, 10 s) on the host and in this workshop, alternating three times per device, gave 98% (CPU), 101% (GPU) and 101% (NPU) of the host's throughput. The differences are within run-to-run variation.

**Humble:** `benchmark-ros` and the RViz tutorial actions work on CPU and GPU. Python `benchmark_app` (`benchmark`) and the NPU fail. See [Humble variants](../../../workshops/docs/humble-and-interop.md#humble-variants).

## Known issues

- **NPU SSD detections (fixed in 2026.5.0):** earlier `ros-jazzy-openvino-wrapper-lib` 2025.3 packages needed a local `build-npu-fix` overlay to publish NPU detections. `ros-jazzy-openvino-wrapper-lib` 2026.5.0-1 fixes this out of the box (reshapes the TensorFlow SSD model to `[1,300,300,3]`, removes the identity resize loop, and runs the backbone on NPU with TensorFlow post-processing on CPU via `HETERO:NPU,CPU`). No overlay or patch is needed.
- **`benchmark_app` and the TensorFlow SSD model:** `setup_models.sh` in `ros-*-openvino-node` 2026.5.0 exports `ssdlite_mobilenet_v2` directly from TensorFlow with dynamic input and NMS output shapes; standalone `benchmark_app` cannot compile the dynamic NMS subgraph on the NPU, so `benchmark` uses the static-shape `face-detection-adas-0001` model instead.
- **OpenCL GPU runtime:** `ros-*-openvino-node` 2026.5.0-1 no longer depends on `intel-opencl-icd` and `robotics-installer` v2026.3.26 installs Level Zero only; the `robotics-ai-suite` SDK hook installs `intel-opencl-icd` automatically.
