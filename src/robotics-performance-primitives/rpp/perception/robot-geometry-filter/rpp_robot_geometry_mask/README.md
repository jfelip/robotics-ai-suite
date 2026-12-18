<!-- Copyright (c) 2026 Intel Corporation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# rpp_robot_geometry_mask

ROS 2 (Jazzy) C++ package that voxelizes URDF robot collision geometry from live joint states
into a bit-packed `robot_geometry_mask_msgs/msg/DenseRobotMask` grid aligned with TSDF/ESDF
volumes, plus a PointCloud2 visualizer for RViz. See the [component README](../README.md) for
mask encoding and voxelization details.

## Nodes and exported libraries

| Artifact                                              | Purpose                                                                      |
| ----------------------------------------------------- | ---------------------------------------------------------------------------- |
| `robot_geometry_mask_node`                            | Reads joint states and publishes packed `DenseRobotMask` frames.             |
| `robot_geometry_mask_visualizer`                      | Converts `DenseRobotMask` into `PointCloud2` and bounds `Marker` messages.   |
| `rpp_robot_geometry_mask::robot_geometry_mask_core`   | Exported URDF collision model and voxel mask rasterizer library.             |
| `rpp_robot_geometry_mask::mask_point_cloud_conversion`| Exported mask-to-`PointCloud2` and bounds-marker conversion library.         |

## Inputs, outputs, and parameters

- **Inputs:** `joint_state_topic` (`sensor_msgs/msg/JointState`), `robot_description` URDF.
- **Outputs:** `output_topic` (default `/robot_geometry/mask`, `DenseRobotMask`),
  `/robot_geometry/mask_points` (`sensor_msgs/msg/PointCloud2`), `/robot_geometry/mask_bounds`
  (`visualization_msgs/msg/Marker`).
- **Configuration:** grid dimensions, voxel size, padding, and `mask.local_voxel_size` (see
  [config/panda_umi.yaml](config/panda_umi.yaml)).

## Build and test

```bash
colcon build --packages-up-to rpp_robot_geometry_mask --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --packages-select rpp_robot_geometry_mask
colcon test-result --verbose
```
