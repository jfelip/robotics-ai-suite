<!-- Copyright (c) 2026 Intel Corporation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Robot geometry mask

ROS 2 (Jazzy) packages that publish the collision geometry of a URDF robot as a bit-packed dense
voxel mask, aligned with a TSDF grid. A TSDF consumer uses the mask to exclude the robot's own
body from the scene geometry. A PointCloud2 visualizer shows the masks in RViz.

- Maintainer: Javier Felip Leon (javier.felip.leon@intel.com)
- License: Apache-2.0. See [LICENSE](LICENSE).
- ROS 2 distribution: Jazzy (Ubuntu 24.04)
- Dependencies, with versions and licenses: [DEPENDENCIES.md](DEPENDENCIES.md)

## Packages

| Package                    | Purpose                                                                                                                                                                                                                                                 |
| -------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `robot_geometry_mask_msgs` | The `DenseRobotMask` message, the wire contract of the mask.                                                                                                                                                                                            |
| `rpp_robot_geometry_mask`  | The `robot_geometry_mask_node` mask publisher, the `robot_geometry_mask_visualizer` adapter, the launch file and a reference configuration. The libraries `robot_geometry_mask_core` and `mask_point_cloud_conversion` are exported for other packages. |

| Path                                                                                                    | Purpose                                                                          |
| ------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------- |
| `rpp_robot_geometry_mask/src/robot_geometry_mask_node.cpp`                                              | The mask node: parameters, joint states in, mask out, optional timing telemetry. |
| `rpp_robot_geometry_mask/src/robot_collision_model.cpp`                                                 | URDF collision model and forward kinematics of the collision bodies.             |
| `rpp_robot_geometry_mask/src/voxel_mask_rasterizer.cpp`                                                 | Local voxel templates and the voxelization of each update.                       |
| `rpp_robot_geometry_mask/src/robot_geometry_mask_visualizer.cpp`, `src/mask_point_cloud_conversion.cpp` | Visualizer: mask validation and conversion to PointCloud2 and a bounds marker.   |
| `rpp_robot_geometry_mask/launch/robot_geometry_mask.launch.py`                                          | Starts the mask node and, optionally, the visualizer.                            |
| `rpp_robot_geometry_mask/config/panda_umi.yaml`                                                         | Reference parameters of the Panda UMI.                                           |
| `rpp_robot_geometry_mask/rviz/robot_geometry_mask.rviz`                                                 | RViz view of the visualizer topics.                                              |

## Topics

| Topic                                   | Type                                          | Purpose                                                   |
| --------------------------------------- | --------------------------------------------- | --------------------------------------------------------- |
| `output_topic` (`/robot_geometry/mask`) | `robot_geometry_mask_msgs/msg/DenseRobotMask` | The complete packed mask, best effort, last message only. |
| `joint_state_topic`                     | `sensor_msgs/msg/JointState`                  | Robot joint states used for forward kinematics.           |
| `/robot_geometry/mask_points`           | `sensor_msgs/msg/PointCloud2`                 | Visualizer: occupied voxel centres.                       |
| `/robot_geometry/mask_bounds`           | `visualization_msgs/msg/Marker`               | Visualizer: grid limits as lines, published once.         |

## Mask format

The packed mask uses x-fastest indexing, least significant bit first:

```text
i = z * size_y * size_x + y * size_x + x
occupied = (data[i >> 3] >> (i & 7)) & 1
```

`header.stamp` is the joint-state timestamp used for forward kinematics. `header.frame_id` is the
grid frame, which is the robot root frame: the grid-to-root transform is the identity and the node
does no TF lookup. `padding` is the configured geometric padding of the collision geometry. Consumers
must check the frame, the grid metadata, the encoding, the payload size and the age of the mask
before they apply it to a TSDF.

A mask represents only the robot's current pose. A TSDF consumer is responsible for matching
timestamps and for robot observations integrated at earlier poses.

## How the mask is computed

Each collision element of the URDF is voxelized once at startup, in its own frame, at
`mask.local_voxel_size`. The result is a set of local cells per element. Each update computes the
forward kinematics of the robot, moves the cached cells into the output grid and sets their bits.
Every occupied voxel is then dilated by a splat radius that covers a rotated local cell, so the mask
has no holes at any pose. Reducing `mask.local_voxel_size` tightens the mask and raises run time and
cache memory; increasing it trades overcoverage for speed.

## Build

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone <repository-url> robot-geometry-filter
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robot_geometry_mask_msgs rpp_robot_geometry_mask \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## Run

The node needs the robot description and the joint states of the robot. Start the robot (hardware
or simulation) first, then run the publisher with the robot's URDF or xacro file and its
parameters:

```bash
ros2 launch rpp_robot_geometry_mask robot_geometry_mask.launch.py \
  robot_description_file:=<path>/panda_umi.urdf.xacro \
  xacro_args:='prefix:=panda_umi_ is_simulation:=true use_upstream_franka:=false' \
  config_file:=<path>/panda_umi.yaml \
  use_sim_time:=true
```

| Launch argument           | Default                 | Meaning                                                |
| ------------------------- | ----------------------- | ------------------------------------------------------ |
| `robot_description_file`  | none (required)         | URDF or xacro file of the collision geometry.          |
| `xacro_args`              | empty                   | Arguments for xacro, given as one string.              |
| `config_file`             | `config/panda_umi.yaml` | Parameter file of the node. Use the one of your robot. |
| `use_sim_time`            | `false`                 | Use the ROS simulation clock.                          |
| `debug_timing`            | `false`                 | Print a one-second timing table (see below).           |
| `enable_debug_visualizer` | `false`                 | Also start the visualizer.                             |

The visualizer converts masks only while `/robot_geometry/mask_points` has a subscriber, and it is
rate limited. Its RViz view is
[`rviz/robot_geometry_mask.rviz`](rpp_robot_geometry_mask/rviz/robot_geometry_mask.rviz):

```bash
rviz2 -d $(ros2 pkg prefix rpp_robot_geometry_mask)/share/rpp_robot_geometry_mask/rviz/robot_geometry_mask.rviz
```

The node processes at most one fresh joint state per timer tick. The publish rate is set by
`max_publish_rate_hz`. With no subscriber to the mask, the node returns before forward kinematics,
voxelization and publishing.

### Timing telemetry

With `debug_timing:=true` the node prints every second a table with the number of successful
sequences, the message payload, and the average and maximum time of the joint-state parsing,
forward kinematics, voxelization, the `publish()` serialization and send, and the total. The
payload excludes the ROS and DDS metadata. Deserialization of the joint state before the callback,
and the asynchronous RMW work after `publish()` returns, are outside the measured time.

## Parameters

Parameters of `robot_geometry_mask` (the node). Parameters without a default are required: the node
stops at startup and names the missing one.

| Parameter                                         | Default                | Meaning                                                             |
| ------------------------------------------------- | ---------------------- | ------------------------------------------------------------------- |
| `robot_description`                               | required               | URDF XML of the collision geometry (set by the launch file).        |
| `robot_root_link`                                 | required               | Root link of the mask. The grid is expressed in this frame.         |
| `joint_state_topic`                               | required               | Joint states of the robot.                                          |
| `grid.size_x`, `grid.size_y`, `grid.size_z`       | required               | Grid dimensions in voxels, positive.                                |
| `grid.origin_x`, `grid.origin_y`, `grid.origin_z` | required               | Lower corner of voxel (0, 0, 0), in `robot_root_link`.              |
| `grid.voxel_size`                                 | required               | Cubic voxel edge, in metres.                                        |
| `grid.frame_id`                                   | `robot_root_link`      | Frame of the published mask. Must be the root frame (no TF lookup). |
| `mask.padding`                                    | required               | Geometric padding of the collision geometry, in metres.             |
| `mask.local_voxel_size`                           | `0.01`                 | Size of the cached local cells, in metres.                          |
| `output_topic`                                    | `/robot_geometry/mask` | Output topic.                                                       |
| `max_publish_rate_hz`                             | `10.0`                 | Maximum publish rate.                                               |
| `joint_state_timeout_sec`                         | `0.5`                  | Joint states older than this are dropped.                           |
| `debug_timing`                                    | `false`                | Timing telemetry (see above).                                       |

Parameters of `robot_geometry_mask_visualizer`:

| Parameter      | Default                       | Meaning                                                                                       |
| -------------- | ----------------------------- | --------------------------------------------------------------------------------------------- |
| `input_topic`  | `/robot_geometry/mask`        | Mask to visualize.                                                                            |
| `output_topic` | `/robot_geometry/mask_points` | PointCloud2 output.                                                                           |
| `bounds_topic` | `/robot_geometry/mask_bounds` | Bounds marker output.                                                                         |
| `max_rate_hz`  | `5.0`                         | Maximum PointCloud2 rate.                                                                     |
| `max_points`   | `0`                           | Maximum points; `0` shows every occupied voxel. Larger masks are decimated deterministically. |

## Reference configuration

`rpp_robot_geometry_mask/config/panda_umi.yaml` is the Panda UMI configuration. A different robot
needs its own file: the grid must cover the robot's workspace, `robot_root_link` must be a link of
its URDF, and `mask.padding` must match the safety margin the consumer expects.

| Key                                     | Panda UMI value             |
| --------------------------------------- | --------------------------- |
| `robot_root_link`, `grid.frame_id`      | `panda_umi_panda_base_link` |
| `joint_state_topic`                     | `/panda_umi/joint_states`   |
| `max_publish_rate_hz`                   | `30.0`                      |
| `grid.size_x` x `size_y` x `size_z`     | `120` x `160` x `100`       |
| `grid.origin_x`, `origin_y`, `origin_z` | `-0.1`, `-0.8`, `0.0`       |
| `grid.voxel_size`                       | `0.01`                      |
| `mask.padding`                          | `0.005`                     |
| `mask.local_voxel_size`                 | `0.01`                      |

## Consumers

- The TSDF pipeline of `tsdf_easd_mc_cpu` (`tsdf_esdf_ros/launch/filtered_esdf_pipeline.launch.py`)
  runs the node with its own robot description and grid, and the visualizer for its RViz view.
- The RPP workspace runs the node in its calibration fixture with synthetic parameters.

## Troubleshooting

| Symptom                                                     | Check                                                                                               |
| ----------------------------------------------------------- | --------------------------------------------------------------------------------------------------- |
| The node exits at startup, naming a parameter               | The parameter is required and missing: add it to the parameter file.                                |
| `failed to parse robot_description URDF`                    | The description is not valid URDF; run xacro on it and check the output.                            |
| `robot root link not found in URDF`                         | `robot_root_link` is not a link of the URDF.                                                        |
| `Dropping stale joint state`                                | The joint-state publisher is slow, or the clocks differ (`use_sim_time`).                           |
| `Robot mask update failed: joint state is missing: <joint>` | The joint states lack a joint of the robot. Publish every movable joint (`required_joint_names()`). |
| No mask on the topic                                        | The node publishes only while a subscriber is connected, and only after a fresh joint state.        |

## Developing

Follow the RPP coding guidelines: ROS 2 C++ style with the repository `.clang-format`, an SPDX
header in every file, and cyclomatic complexity of at most 15 per function. The C++ passes
`ament_clang_format`, the launch file passes `ament_flake8` and `ament_pep257`, and the manifests and
CMake lists pass `ament_xmllint` and `ament_lint_cmake`. With `BUILD_TESTING` enabled,
`colcon test --packages-select robot_geometry_mask_msgs rpp_robot_geometry_mask` runs these checks.
The unit tests of this package live in the RPP workspace, which compiles them against the installed
package.
