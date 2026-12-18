# Semantic vision perception pipeline

![Four-camera semantic surflets and fused object hypotheses](assets/semantic-surflets-4x-views-fused.png)

Multi-camera RGB-D semantic instance segmentation, per-camera semantic surflet geometry,
conservative cross-view association, and 3D object tracking accelerated with OpenVINO.

- **Maintainer:** David I. Gonzalez Aguirre (`david.i.gonzalez.aguirre@intel.com`)
- **License:** Apache-2.0
- **Version:** 0.1.0

## Packages

| Package                                                    | Purpose                                                                           |
| ---------------------------------------------------------- | --------------------------------------------------------------------------------- |
| [`semantic_vision_core`](semantic_vision_core/README.md)   | Standalone ROS-free C++17 library (OpenVINO YOLO26-seg, surflet geometry, fusion) |
| [`semantic_vision_msgs`](semantic_vision_msgs/README.md)   | ROS 2 message interfaces for vision instances, surflets, hypotheses, and tracks   |
| [`semantic_vision_ros`](semantic_vision_ros/README.md)     | ROS 2 Jazzy nodes, N-camera launch files, RViz config, and message adapters       |

## Architecture

```mermaid
flowchart LR
  Cams["RGB-D cameras (1..N)"] --> Infer["vision_infer_node (OpenVINO)"]
  Infer -->|"vision_instances"| Surflet["semantic_surflet_node (xN)"]
  Cams -->|"RGB + Depth + CameraInfo"| Surflet
  Surflet -->|"semantic_surflets"| Fusion["multiview_semantic_surflet_fusion_node"]
  TF["/tf_static"] --> Fusion
  Fusion -->|"/multiview_semantic_surflet_fusion/tracks"| Down["Manipulation & RViz"]
```

<details>
<summary>ASCII source</summary>

```text
RGB-D cameras (1..N)
  |--> RGB ----------> vision_infer_node (OpenVINO YOLO26-seg)
  |                          | /<cam>/vision_instances
  |                          v
  +--> RGB+Depth+Info -> semantic_surflet_node (xN)
                             | /<cam>/semantic_surflets
                             v
  /tf_static ---------> multiview_semantic_surflet_fusion_node
                             | /multiview_semantic_surflet_fusion/tracks
                             v
                        Manipulation & RViz
```

</details>

See [../../../GLOSSARY.md](../../../GLOSSARY.md) for canonical domain terms.

## Build and test

### Standalone C++ core (no ROS 2 required)

```bash
cmake -S semantic_vision_core -B build/semantic_vision_core \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=ON \
  -DOpenVINO_DIR=/opt/openvino/lib/python3.12/site-packages/openvino/cmake
cmake --build build/semantic_vision_core -j
ctest --test-dir build/semantic_vision_core --output-on-failure
```

### ROS 2 Jazzy workspace (`colcon`)

Build `rpp_camera_msgs` and `rpp_camera_shm` alongside these three packages in a ROS 2 Jazzy
workspace:

```bash
colcon build --packages-select semantic_vision_core semantic_vision_msgs semantic_vision_ros \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --packages-select semantic_vision_core semantic_vision_msgs semantic_vision_ros
colcon test-result --verbose
```

## Runtime models

No YOLO26 weights or OpenVINO IR binaries are stored in Git. See [models/README.md](models/README.md)
for generating runtime OpenVINO artifacts locally with `--accept-model-license=AGPL-3.0`.

## Quick start

```bash
ros2 launch semantic_vision_ros semantic_perception.launch.py \
  camera_names:=back_yn,front_yn,front_yp,back_yp \
  base_frame_id:=base_link \
  models_dir:=/path/to/models/semantic \
  device:=GPU \
  model_size:=large \
  imgsz:=1280 \
  image_transport:=shm
```

Use `image_transport:=image` for raw ROS `sensor_msgs/msg/Image` inputs or
`image_transport:=compressed` (with optional `depth_image_transport:=image|compressed`) across
hosts. Pass `enable_visualizer:=true` and `rviz:=true` for per-camera RViz inspection.

## Documentation

- [../../../GLOSSARY.md](../../../GLOSSARY.md): canonical domain vocabulary.
- [DEPENDENCIES.md](DEPENDENCIES.md): declared external dependencies, versions, and licenses.
- [models/README.md](models/README.md): pinned YOLO26 source lock and OpenVINO export workflow.
- [NOTICE](NOTICE): third-party notices and model licensing terms.
