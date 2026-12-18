# tf_utils

Python helpers for working with ROS 2 transforms (tf2). The package lets you
handle poses as plain numpy arrays: look up frames, convert between numpy,
4x4 matrices and ROS messages, broadcast transforms, transform twists,
wrenches and point arrays, and use basic quaternion and Euler utilities.

`tf_utils` is a library, not a ROS node. Other ROS 2 Python packages import it.

## Features

- Frame lookups that return numpy poses, or `None` if the transform is unavailable
- Pose, twist, wrench and point transforms between frames
- Broadcasting numpy poses as tf2 transforms
- Conversions between numpy poses, 4x4 matrices, `geometry_msgs` and tf2 messages
- Quaternion and Euler (roll, pitch, yaw) helpers, slerp, and pose averaging
- PointCloud2 creation from numpy arrays (x, y, z as float32)

## Conventions

**Native pose.** A numpy array `[x, y, z, qx, qy, qz, qw]`. Position is in
meters. The quaternion has `w` last, the same order as `geometry_msgs`.

**Angles.** Euler angles are in radians, except `pose_xyzrpy_to_pose_np`,
which takes degrees.

**Frames.** `get_frame_pose_np(target, source, ...)` returns the pose of `source`
expressed in `target`, which is the transform that maps points from `source`
to `target`. `publish_np_transform(source, target, ...)` broadcasts the same
relation, with `target` as the parent frame.

**Logging.** Warnings and errors go to the rclpy logger named `tf_utils`.

## Requirements

This package targets ROS 2 Jazzy on Python 3.12.

| Dependency           | Kind           | Version                      | License      | Declared in |
| -------------------- | -------------- | ---------------------------- | ------------ | ----------- |
| rclpy                | ROS 2 package  | ROS 2 Jazzy                  | Apache-2.0   | package.xml |
| tf2_ros              | ROS 2 package  | ROS 2 Jazzy                  | BSD          | package.xml |
| geometry_msgs        | ROS 2 package  | ROS 2 Jazzy                  | Apache-2.0   | package.xml |
| sensor_msgs          | ROS 2 package  | ROS 2 Jazzy                  | Apache-2.0   | package.xml |
| builtin_interfaces   | ROS 2 package  | ROS 2 Jazzy                  | Apache-2.0   | package.xml |
| python3-numpy        | Python package | 1.26.4 (Ubuntu 24.04 noble) | BSD-3-Clause | package.xml |
| python3-transforms3d | Python package | 0.4.1 (Ubuntu 24.04 noble)  | BSD          | package.xml |

Install the dependencies with rosdep, using the keys in `package.xml`.

Versions are not pinned in `package.xml`. The table lists the versions that the
target distribution provides. The ROS packages follow the Jazzy release.

## Installation

From the RPP workspace root, install dependencies and build `tf_utils`:

```bash
rosdep install --from-paths rpp/infra/tf-utils --ignore-src -y
colcon build --base-paths rpp/infra/tf-utils --packages-select tf_utils
source install/setup.bash
```

Import it in Python:

```python
import tf_utils as tfu
```

## Usage

```python
import numpy as np
import tf_utils as tfu

# tf_buffer is a tf2_ros.Buffer filled by a tf2_ros.TransformListener.
# tf_broadcaster is a tf2_ros.TransformBroadcaster.
# stamp is a builtin_interfaces/Time message, for example
# node.get_clock().now().to_msg().

# Pose of camera_link expressed in world, as [x, y, z, qx, qy, qz, qw].
pose_world_cam = tfu.get_frame_pose_np("world", "camera_link", tf_buffer)

# Express a pose given in camera_link in the world frame.
pose_cam = np.array([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])
pose_world = tfu.transform_pose_np(pose_cam, "camera_link", "world", tf_buffer)

# Broadcast tool0 as a transform with base_link as its parent.
tool0_in_base = np.array([0.5, 0.0, 0.2, 0.0, 0.0, 0.0, 1.0])
tfu.publish_np_transform("tool0", "base_link", tool0_in_base, tf_broadcaster, stamp)
```

## API

| Group                   | Functions |
| ----------------------- | --------- |
| Frame lookup            | `get_frame_pose_tf`, `get_frame_pose_np`, `transform_pose_np`, `transform_twist`, `transform_wrench` |
| Broadcasting            | `publish_np_transform`, `pose_np_to_transform` |
| Native pose conversions | `pose_np_to_mat`, `mat_to_pose_np`, `pose_np_to_pose`, `pose_to_pose_np`, `pose_np_to_pose_stamped`, `pose_xyzrpy_to_pose_np`, `SE3_inverse` |
| Message conversions     | `pose_to_mat`, `mat_to_pose`, `transform_to_pose_np`, `transform_to_pose`, `transform_to_mat`, `wrench_to_np` |
| Points                  | `transform_points`, `transform_points_np`, `pointcloud_np2_pointcloud_msg` |
| Orientation             | `quat_to_rpy`, `rpy_to_quat`, `angle_from_two_quats`, `look_at`, `qslerp` |
| Pose math               | `twist_from_pose_np_diff`, `average_poses_np`, `interpolate_poses_np`, `format_pose_np` |

Every function has a Google-style docstring that describes its arguments and
return value. Functions that raise on purpose document it in a Raises section.

## Behavior notes

- Lookup functions that take `print_exception` (the `get_frame_pose_*` functions)
  return `None` when the transform is unavailable. Set `print_exception=False`
  to suppress the warning.
- `transform_pose_np` and `transform_points` return `None` when the transform is
  unavailable. `transform_twist` and `transform_wrench` raise
  `tf2_ros.TransformException`.
- `pose_np_to_pose_stamped` leaves the header stamp at its default value when
  no `stamp` is given.
- `look_at` does not modify the arrays that it receives.

## Development

This repository ships no tests or benchmarks. Lint runs through
`colcon test`, which runs `ament_flake8` and `ament_pep257` via
`ament_lint_auto`. The code follows PEP 8 with lines of up to 100 characters,
Google-style docstrings, and type hints on function signatures.

## Third-party code

The `qslerp` function is adapted from spatialmath-python under the MIT License.
See [NOTICE](NOTICE).

## License

Apache-2.0. See [LICENSE](LICENSE). Source files carry SPDX headers.

## Maintainer

jfelip (javier.felip.leon@intel.com)
