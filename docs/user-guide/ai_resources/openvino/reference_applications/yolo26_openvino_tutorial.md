# OpenVINO™ YOLO26 Tutorial

This tutorial serves as an example for understanding the utilization of the ROS 2 OpenVINO™ toolkit
with Ultralytics YOLO26 models. It outlines the steps for installing the YOLO26 package and executing
the YOLO26 pipelines of the ROS 2 OpenVINO™ node, using a USB camera image as the input.
Seven tasks are available, from object detection to depth estimation, and each one publishes its
results on a ROS 2 topic.

The YOLO26 package contains no code of its own. It installs the ROS 2 OpenVINO™ toolkit, the object
messages, and the dependencies needed for the model export. The pipelines are launched directly
from the `openvino_node` package.

## Source Code

The source code of this component can be found here:
[Object-Detection](https://github.com/open-edge-platform/robotics-ai-suite/tree/main/src/components/object-detection)

## Getting Started

### Prerequisites

Complete the [Getting Started](../../../platform_foundation/getting_started.md) guide before continuing.

Connect a USB camera before you launch a pipeline.

### Install Deb package

::::{tab-set}
:::{tab-item} **Jazzy**
:sync: jazzy

```bash
sudo apt install ros-jazzy-openvino-yolo26
```

:::
:::{tab-item} **Humble**
:sync: humble

```bash
sudo apt install ros-humble-openvino-yolo26
```

:::
::::

## Run Demo with USB Camera Input

1. Export the model. The first export creates a Python virtual environment with the
   `ultralytics` package, which takes a few minutes and about 2 GB of disk space:

   ```bash
   ros2 run openvino_node setup_models.sh --sample pipeline_yolo26_detection
   ```

2. Launch the object detection pipeline:

   ```bash
   ros2 launch openvino_node pipeline_yolo26_detection.launch.py
   ```

   The ``rqt_image_view`` window opens and shows the camera image with the detections drawn on it.

3. Check the results from a second terminal:

   ```bash
   ros2 topic hz /ros2_openvino_toolkit/detected_objects
   ```

> [!NOTE]
> Add `fetch_models:=true` to the launch command to export a missing model before the
> pipeline starts. In this case, step 1 is not needed.

To close this application, type ``Ctrl-c`` in the terminal where you ran the launch command.

## Run Other Tasks

Every task follows the same two commands. Replace `<task>` with `detection`, `segmentation`,
`pose`, `obb`, `classification`, `semantic` or `depth`:

```bash
ros2 run openvino_node setup_models.sh --sample pipeline_yolo26_<task>
ros2 launch openvino_node pipeline_yolo26_<task>.launch.py
```

For example, to run keypoint detection on the GPU:

```bash
ros2 run openvino_node setup_models.sh --sample pipeline_yolo26_pose
ros2 launch openvino_node pipeline_yolo26_pose.launch.py device:=GPU
```

To export the models of all tasks at once:

```bash
ros2 run openvino_node export_yolo26.sh --tasks all
```

The following tasks are available:

| Task | Launch file | Model | Result topic | Message |
| --- | --- | --- | --- | --- |
| Object detection | `pipeline_yolo26_detection.launch.py` | `yolo26n` | `/ros2_openvino_toolkit/detected_objects` | `object_msgs/msg/ObjectsInBoxes` |
| Instance segmentation | `pipeline_yolo26_segmentation.launch.py` | `yolo26n-seg` | `/ros2_openvino_toolkit/segmented_objects` | `object_msgs/msg/ObjectsInMasks` |
| Keypoint detection (pose) | `pipeline_yolo26_pose.launch.py` | `yolo26n-pose` | `/ros2_openvino_toolkit/detected_keypoints` | `object_msgs/msg/ObjectsWithKeypoints` |
| Oriented bounding boxes | `pipeline_yolo26_obb.launch.py` | `yolo26n-obb` | `/ros2_openvino_toolkit/detected_oriented_objects` | `object_msgs/msg/ObjectsInOrientedBoxes` |
| Classification | `pipeline_yolo26_classification.launch.py` | `yolo26n-cls` | `/ros2_openvino_toolkit/classified_objects` | `object_msgs/msg/Objects` |
| Semantic segmentation | `pipeline_yolo26_semantic.launch.py` | `yolo26n-sem` | `/ros2_openvino_toolkit/segmented_objects` | `object_msgs/msg/ObjectsInMasks` |
| Depth estimation | `pipeline_yolo26_depth.launch.py` | `yolo26n-depth` | `/ros2_openvino_toolkit/depth_image` | `sensor_msgs/msg/Image` (`32FC1`, in meters) |

All pipelines also publish the annotated camera image on ``/ros2_openvino_toolkit/image_rviz``.

## Launch Arguments

```bash
device:
```

The OpenVINO™ inference device for all models of the pipeline, for example `CPU`, `GPU`, `NPU`
or `AUTO`. If not specified, the `engine` value of the pipeline YAML file is used.

```bash
viewer:
```

The viewer for the annotated image: `rqt` (default), `rviz2` or `none`.

```bash
fetch_models:
```

If `true`, the missing models are exported before the pipeline starts.

```bash
yaml_path:
```

The path of your own pipeline YAML file. Start from a sample file in
`/opt/ros/<distro>/share/openvino_node/param/`, for example `pipeline_yolo26_detection.yaml`.
A file passed with `yaml_path` is used as it is, so write absolute paths and set `engine`
in the file, because `device` only changes the sample file.

## Other considerations

The YOLO26 code and weights are provided by Ultralytics under
[AGPL-3.0 or an Enterprise license](https://www.ultralytics.com/license). The export script
downloads them to your machine; they are not part of the Debian packages. Check that the
license fits your use.

This package requires the ROS 2 OpenVINO™ toolkit 2026.5.0 or later.

The `setup_models.sh` script exports the models with `export_yolo26.sh`. You can also run that
script directly and select the tasks with `--tasks`, the model size (`n`, `s`, `m`, `l`, `x`)
with `--size`, and the precision (`FP32`, `FP16`, `INT8`) with `--precision`. The default is
the `n` size in `FP16` precision. `INT8` models are calibrated on the small default dataset of
Ultralytics, so check their accuracy before you use them.

The models are stored in `models/yolo26/<model>/<precision>/` of the models directory, together
with a `<model>.labels` file that holds the class names. The models directory is
`~/.local/share/openvino_toolkit`, or `$OPENVINO_TOOLKIT_DIR` when the variable is set. Set the
variable before the export and before the launch.

The pretrained oriented bounding boxes model is trained on aerial images (DOTA), and the
pretrained semantic segmentation model is trained on street scenes (Cityscapes), so they give
few results on other images.

### Troubleshooting

For general robot issues, refer to
the [troubleshooting guide](../../../resources/troubleshooting).
