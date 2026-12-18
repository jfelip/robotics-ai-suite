# `tsdf_esdf_ros`

ROS 2 nodes, launch files, and storage adapters for the standalone `tsdf_esdf_cpu` library.

- **Maintainer:** David I. Gonzalez Aguirre (`david.i.gonzalez.aguirre@intel.com`)
- **License:** Apache-2.0
- **Version:** 0.1.0

## Nodes

| Executable                     | Inputs                                                        | Outputs / Services                                          |
| ------------------------------ | ------------------------------------------------------------- | ----------------------------------------------------------- |
| `tsdf_esdf_snapshot_provider`  | Depth (`shm`, `image`, or `compressed`), `CameraInfo`, `/tf`  | `snapshot/manifest`, service `reconnect_cameras`            |
| `tsdf_esdf_field_stream`       | `snapshot/manifest`, `/robot_geometry/mask` (optional)        | `field/tsdf`, `field/esdf`                                  |
| `tsdf_esdf_esdf_consumer_node` | `field/esdf`                                                  | Service `query_esdf` (`tsdf_esdf_msgs/srv/QueryEsdf`)       |
| `tsdf_esdf_mesh_node`          | `field/tsdf`, `field/esdf`                                    | `field/mesh` (pauses when no subscribers)                   |
| `tsdf_esdf_point_cloud`        | `field/esdf`                                                  | `field/esdf_points`, `.../negative`, `.../zero` (sub-gated) |
| `tsdf_esdf_field_visualizer`   | `field/tsdf`, `field/esdf`                                    | `field/markers/*` RViz `Marker` layers (subscriber-gated)   |
| `tsdf_esdf_mesh_visualizer`    | `field/mesh`                                                  | `field/markers/mesh_surface` RViz `Marker` (sub-gated)      |

## Launch files

| Launch file                       | Purpose                                                                      |
| --------------------------------- | ---------------------------------------------------------------------------- |
| `filtered_esdf_pipeline.launch.py` | Full pipeline with optional robot masking (`robot_description_file`), mesh, and point cloud |
| `capture_field_pipeline.launch.py` | Unmasked capture-to-ESDF pipeline with optional mesh, consumer, and RViz markers |
| `field_visualizer.launch.py`       | Standalone RViz marker visualizer subscribing to `field/tsdf` and `field/esdf` |

### Standalone launch (without a robot description package)

`filtered_esdf_pipeline.launch.py` does not depend on any specific robot package. Pass
`robot_description_file` (and optionally `robot_description_pkg` plus `tf_prefix`) to enable the
robot geometry mask nodes, or leave it empty to run without launching mask nodes:

```bash
# With a robot xacro/URDF for self-filtering:
ros2 launch tsdf_esdf_ros filtered_esdf_pipeline.launch.py \
  robot_description_pkg:=my_robot_description \
  robot_description_file:=urdf/my_robot.urdf.xacro \
  tf_prefix:=my_robot_ \
  image_transport:=image

# Without launching mask nodes (e.g. external mask or require_robot_mask:=false in config):
ros2 launch tsdf_esdf_ros filtered_esdf_pipeline.launch.py \
  config_file:=/path/to/pipeline.yaml \
  image_transport:=image
```

## Snapshot provider camera input

`tsdf_esdf_snapshot_provider` reads each camera's aligned depth through one of three transports,
selected by the `image_transport` parameter:

| Value        | Subscriptions per camera                               | Topic parameters                                                |
| ------------ | ------------------------------------------------------ | --------------------------------------------------------------- |
| `shm`        | `rpp_camera_shm` frame subscriber (default)            | `depth_shm_region_topic_pattern`, `depth_shm_frame_topic_pattern` |
| `image`      | `sensor_msgs/msg/Image` (`16UC1`)                      | `depth_image_topic_pattern`                                     |
| `compressed` | `image_transport` `compressedDepth` (`16UC1`)          | `depth_image_topic_pattern`                                     |

Only the subscriptions for the selected transport are created. Camera QoS follows
`camera_qos_reliable` (best-effort by default).

## Field-stream restart identity

The `field_instance_id` startup parameter is a **Field Label** (1 to 31 bytes, defaulting to
`field`). Empty or longer labels fail startup. On node construction, `make_field_instance_id()`
appends `-` and a 32-hex-digit incarnation suffix (at most 64 bytes total) so consumers recognize
a restarted producer immediately even when `product_sequence` resets.

## Key parameters

Defaults are declared in code (`base_link` frame) and overridden via YAML
([config/filtered_esdf_pipeline.yaml](config/filtered_esdf_pipeline.yaml)):

- **Snapshot provider:** `camera_ids`, `image_transport`, `update_mode` (`cohort` or
  `latest_available`), `minimum_observation_count`, `reference_frame_id`, `max_skew_ms`,
  `max_image_age_ms`, `max_tf_age_ms`, `queue_capacity`, `camera_qos_reliable`.
- **Field stream:** `grid_nx`, `grid_ny`, `grid_nz`, `voxel_size_m`, `origin_x_m`, `origin_y_m`,
  `origin_z_m`, `grid_frame_id`, `esdf_calculator` (`wavefront` or `euclidean`),
  `tsdf_truncation_distance_m`, `confirmed_multiview`, `max_update_rate_hz`, `require_robot_mask`,
  `robot_mask_topic`, `max_robot_mask_age_ms`, `max_robot_mask_capture_skew_ms`,
  `robot_mask_history_sec`, `field_instance_id`.

## Build and test

```bash
colcon build --packages-select tsdf_esdf_cpu tsdf_esdf_msgs tsdf_esdf_ros \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --packages-select tsdf_esdf_ros
colcon test-result --verbose
```
