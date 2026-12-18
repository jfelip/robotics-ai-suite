# TSDF/ESDF CPU perception pipeline

CPU multi-camera Truncated Signed Distance Field (TSDF), Euclidean Signed Distance Field (ESDF),
and Marching Cubes surface reconstruction with a ROS 2 Jazzy integration layer.

- **Maintainer:** David I. Gonzalez Aguirre (`david.i.gonzalez.aguirre@intel.com`)
- **License:** Apache-2.0
- **Version:** 0.1.0

## Packages

| Package                                        | Purpose                                                               |
| ---------------------------------------------- | --------------------------------------------------------------------- |
| [`tsdf_esdf_cpu`](tsdf_esdf_cpu/README.md)     | Standalone ROS-free C++11 core library (geometry, TSDF, ESDF, mesh)   |
| [`tsdf_esdf_msgs`](tsdf_esdf_msgs/README.md)   | Bounded ROS 2 messages and `QueryEsdf` service                        |
| [`tsdf_esdf_ros`](tsdf_esdf_ros/README.md)     | ROS 2 nodes, launch files, RViz configs, and storage adapters         |

## Architecture

The runtime separates capture synchronization, field reconstruction, downstream consumers, and
visualization into independent ROS 2 processes:

```text
depth cameras (1..4) + CameraInfo + TF
                 |
                 v
  tsdf_esdf_snapshot_provider (P0)  -- /snapshot/manifest
                 |
                 v
    tsdf_esdf_field_stream (P1)     <-- /robot_geometry/filtered_mask (optional)
         |               |
   /field/tsdf      /field/esdf
         |               |
         +-------+-------+-------+----------------+
                 |               |                |
                 v               v                v
        tsdf_esdf_mesh_node  esdf_consumer  point_cloud / field_visualizer
```

See [../../../GLOSSARY.md](../../../GLOSSARY.md) for canonical domain terms.

## Build and test

### Standalone C++ core (no ROS 2 required)

```bash
cmake -S tsdf_esdf_cpu -B build/tsdf_esdf_cpu \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=ON
cmake --build build/tsdf_esdf_cpu -j
ctest --test-dir build/tsdf_esdf_cpu --output-on-failure
```

### ROS 2 Jazzy workspace (`colcon`)

Build `rpp_camera_msgs`, `rpp_camera_shm`, and `robot_geometry_mask_msgs` alongside these three
packages in a ROS 2 Jazzy workspace:

```bash
colcon build --packages-select tsdf_esdf_cpu tsdf_esdf_msgs tsdf_esdf_ros \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --packages-select tsdf_esdf_cpu tsdf_esdf_msgs tsdf_esdf_ros
colcon test-result --verbose
```

## Quick start

### Robot-filtered ESDF pipeline

Start the filtered pipeline with your site YAML and robot description (or omit
`robot_description_file` to run without launching `rpp_robot_geometry_mask`):

```bash
ros2 launch tsdf_esdf_ros filtered_esdf_pipeline.launch.py \
  config_file:=/path/to/filtered_esdf_pipeline.yaml \
  robot_description_pkg:=panda_umi_description \
  robot_description_file:=urdf/panda_umi.urdf.xacro \
  tf_prefix:=panda_umi_ \
  image_transport:=shm
```

Use `image_transport:=image` for `sensor_msgs/msg/Image` (`16UC1`) or
`image_transport:=compressed` for `compressedDepth` streams across hosts.

### Unmasked pipeline

For standalone depth testing without robot masking:

```bash
ros2 launch tsdf_esdf_ros capture_field_pipeline.launch.py \
  reference_frame_id:=base_link \
  grid_frame_id:=base_link \
  image_transport:=image
```

## Documentation

- [../../../GLOSSARY.md](../../../GLOSSARY.md): canonical domain vocabulary.
- [DEPENDENCIES.md](DEPENDENCIES.md): declared external dependencies, versions, and licenses.
