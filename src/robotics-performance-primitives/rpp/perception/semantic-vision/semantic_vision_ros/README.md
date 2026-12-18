# `semantic_vision_ros`

ROS 2 Jazzy nodes, launch files, RViz configuration, and message adapters for the multi-camera
semantic perception pipeline.

- **Maintainer:** David I. Gonzalez Aguirre (`david.i.gonzalez.aguirre@intel.com`)
- **License:** Apache-2.0
- **Version:** 0.1.0

## Nodes

| Node                                     | Inputs                                                                         | Outputs                                                                                             | Key parameters                                                                 |
| ---------------------------------------- | ------------------------------------------------------------------------------ | --------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------ |
| `vision_infer_node`                      | `/<cam>/color/image_raw` (`shm`, `image`, or `compressed`)                     | `/<cam>/vision_instances` (`VisionInstanceArray`)                                                   | `models_dir`, `device`, `model_size`, `precision`, `imgsz`, `processing_enabled` |
| `semantic_surflet_node`                  | `/<cam>/vision_instances`, `/<cam>/color/image_raw`, depth, `camera_info`      | `/<cam>/semantic_surflets` (`SemanticSurfletArray`)                                                 | `stream_id`, `image_transport`, `depth_image_transport`, `depth_scale_m`       |
| `multiview_semantic_surflet_fusion_node` | `/<cam>/semantic_surflets` (N cameras), `/tf_static`                           | `/multiview_semantic_surflet_fusion/hypotheses`, `/multiview_semantic_surflet_fusion/tracks`, markers | `base_frame_id`, `camera_ids`, `track_confirmation_observations`, `track_max_match_distance_m` |
| `semantic_surflet_visualizer`            | `/<cam>/semantic_surflets` (optional; idles with zero active subscribers)      | `/<cam>/semantic_surflet_*` markers and debug overlays                                              | `input_topic`, `mesh_grid_stride`, `publish_debug_topics`                      |

## Launch files

| Launch file                     | Purpose                                                                                      |
| ------------------------------- | -------------------------------------------------------------------------------------------- |
| `semantic_perception.launch.py` | Full N-camera pipeline (inference + N surflet nodes + multiview fusion + optional visualizer) |
| `vision_infer.launch.py`        | Standalone single-camera `vision_infer_node` launch                                          |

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

Pass `enable_visualizer:=true` and `rviz:=true` to enable per-camera debug markers and RViz.

## Build and test

```bash
colcon build --packages-select semantic_vision_core semantic_vision_msgs semantic_vision_ros \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --packages-select semantic_vision_core semantic_vision_msgs semantic_vision_ros
colcon test-result --verbose
```

See [../../../../GLOSSARY.md](../../../../GLOSSARY.md) for canonical domain terms.
