# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Helpers for working with ROS 2 transforms (tf2).

Poses are numpy arrays in the native format ``[x, y, z, qx, qy, qz, qw]``:
position followed by an orientation quaternion with ``w`` last. Homogeneous
transformation matrices are 4x4 numpy arrays.
"""

import numpy as np
import tf2_ros
import transforms3d as tf3d
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Pose, PoseStamped, TransformStamped, TwistStamped, WrenchStamped
from numpy.typing import ArrayLike
from rclpy.duration import Duration
from rclpy.logging import get_logger
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField

__all__ = [
    "transform_pose_np",
    "get_frame_pose_tf",
    "get_frame_pose_np",
    "pose_xyzrpy_to_pose_np",
    "publish_np_transform",
    "pose_to_mat",
    "pose_np_to_mat",
    "mat_to_pose_np",
    "mat_to_pose",
    "look_at",
    "pose_np_to_transform",
    "pose_to_pose_np",
    "pose_np_to_pose",
    "pose_np_to_pose_stamped",
    "transform_to_pose_np",
    "transform_to_pose",
    "transform_to_mat",
    "wrench_to_np",
    "transform_wrench",
    "transform_twist",
    "transform_points_np",
    "transform_points",
    "pointcloud_np2_pointcloud_msg",
    "average_poses_np",
    "interpolate_poses_np",
    "qslerp",
    "angle_from_two_quats",
    "twist_from_pose_np_diff",
    "quat_to_rpy",
    "rpy_to_quat",
    "format_pose_np",
    "SE3_inverse",
]

_LOGGER = get_logger("tf_utils")


def transform_pose_np(pose: np.ndarray, source_frame: str, target_frame: str,
                      tf_buffer: tf2_ros.Buffer) -> np.ndarray | None:
    """Express a pose given in one frame in another frame.

    Args:
        pose: Pose in source_frame as [x, y, z, qx, qy, qz, qw].
        source_frame: Frame that pose is expressed in.
        target_frame: Frame to express the pose in.
        tf_buffer: ROS tf buffer used to look up the frame transform.

    Returns:
        The pose in target_frame as [x, y, z, qx, qy, qz, qw], or None if
        the transform is not available.
    """
    source2target = get_frame_pose_np(target_frame, source_frame, tf_buffer)
    if source2target is None:
        return None
    pose_tf = pose_np_to_mat(source2target) @ pose_np_to_mat(pose)
    return mat_to_pose_np(pose_tf)


def get_frame_pose_tf(target_frame: str, source_frame: str,
                      tf_buffer: tf2_ros.Buffer,
                      tf_time: Time = Time(seconds=0, nanoseconds=0),
                      timeout: float = 0.1,
                      print_exception: bool = True) -> TransformStamped | None:
    """Look up the transform converting points from source_frame to target_frame.

    Args:
        target_frame: Frame to transform points into.
        source_frame: Frame to transform points from.
        tf_buffer: ROS tf buffer used for the lookup.
        tf_time: Time at which the transform is requested. Zero requests the
            most recent transform available.
        timeout: Seconds to wait for the transform to become available.
        print_exception: Log a warning if the lookup fails.

    Returns:
        The transform from source_frame to target_frame, or None if the
        lookup fails.
    """
    try:
        return tf_buffer.lookup_transform(target_frame=target_frame,
                                          source_frame=source_frame,
                                          time=tf_time,
                                          timeout=Duration(seconds=timeout))
    except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException, tf2_ros.TimeoutException) as e:
        if print_exception:
            _LOGGER.warning(f"Lookup transform failed. {source_frame} => {target_frame}: {e}")
        return None


def get_frame_pose_np(target_frame: str, source_frame: str,
                      tf_buffer: tf2_ros.Buffer,
                      tf_time: Time = Time(seconds=0, nanoseconds=0),
                      timeout: float = 0.1,
                      print_exception: bool = True) -> np.ndarray | None:
    """Get the pose of source_frame expressed in target_frame.

    The result is the transform that maps points from source_frame to
    target_frame.

    Args:
        target_frame: Frame to express the pose in.
        source_frame: Frame whose pose is returned.
        tf_buffer: ROS tf buffer used for the lookup.
        tf_time: Time at which the transform is requested. Zero requests the
            most recent transform available.
        timeout: Seconds to wait for the transform to become available.
        print_exception: Log a warning if the lookup fails.

    Returns:
        The pose as [x, y, z, qx, qy, qz, qw], or None if the transform is
        not available.
    """
    tf_res = get_frame_pose_tf(target_frame, source_frame, tf_buffer, tf_time, timeout,
                               print_exception)

    if tf_res is None:
        return None

    return np.array([tf_res.transform.translation.x, tf_res.transform.translation.y,
                     tf_res.transform.translation.z, tf_res.transform.rotation.x,
                     tf_res.transform.rotation.y, tf_res.transform.rotation.z,
                     tf_res.transform.rotation.w])


def pose_xyzrpy_to_pose_np(pose: np.ndarray) -> np.ndarray:
    """Convert a pose from position and Euler angles to the native format.

    Args:
        pose: [x, y, z, roll, pitch, yaw] with the position in meters and the
            angles in degrees.

    Returns:
        The pose as [x, y, z, qx, qy, qz, qw].
    """
    q = tf3d.euler.euler2quat(np.deg2rad(pose[3]), np.deg2rad(pose[4]), np.deg2rad(pose[5]))
    return np.array([pose[0], pose[1], pose[2], q[1], q[2], q[3], q[0]])


def publish_np_transform(source_frame: str, target_frame: str,
                         transform_np: np.ndarray,
                         tf_pub: tf2_ros.TransformBroadcaster,
                         stamp: TimeMsg) -> None:
    """Broadcast a pose as a transform between two frames.

    Args:
        source_frame: Child frame of the transform.
        target_frame: Parent frame of the transform.
        transform_np: Pose of source_frame in target_frame as
            [x, y, z, qx, qy, qz, qw].
        tf_pub: Transform broadcaster used to send the transform.
        stamp: Timestamp of the transform as a builtin_interfaces Time message.
    """
    tf_pub.sendTransform(pose_np_to_transform(transform_np, source_frame, target_frame, stamp))


def pose_to_mat(pose: Pose) -> np.ndarray:
    """Convert a geometry_msgs Pose to a 4x4 homogeneous matrix.

    Args:
        pose: Pose message.

    Returns:
        The 4x4 transformation matrix.
    """
    pose_q = [pose.orientation.w, pose.orientation.x, pose.orientation.y,
              pose.orientation.z]
    return tf3d.affines.compose(T=[pose.position.x, pose.position.y,
                                   pose.position.z],
                                R=tf3d.quaternions.quat2mat(pose_q),
                                S=np.zeros(3),
                                Z=np.ones(3))


def pose_np_to_mat(pose_np: np.ndarray) -> np.ndarray:
    """Convert a native pose to a 4x4 homogeneous matrix.

    Args:
        pose_np: Pose as [x, y, z, qx, qy, qz, qw].

    Returns:
        The 4x4 transformation matrix.
    """
    pose_q = [pose_np[6], pose_np[3], pose_np[4], pose_np[5]]
    return tf3d.affines.compose(T=pose_np[0:3],
                                R=tf3d.quaternions.quat2mat(pose_q),
                                S=np.zeros(3),
                                Z=np.ones(3))


def mat_to_pose_np(pose_mat: np.ndarray) -> np.ndarray:
    """Convert a 4x4 homogeneous matrix to a native pose.

    Args:
        pose_mat: 4x4 transformation matrix.

    Returns:
        The pose as [x, y, z, qx, qy, qz, qw].
    """
    T, R, _, _ = tf3d.affines.decompose(pose_mat)
    q = tf3d.quaternions.mat2quat(R)
    return np.array([T[0], T[1], T[2],
                     q[1], q[2], q[3], q[0]])


def mat_to_pose(pose_mat: np.ndarray) -> Pose:
    """Convert a 4x4 homogeneous matrix to a geometry_msgs Pose.

    Args:
        pose_mat: 4x4 transformation matrix.

    Returns:
        The pose message.
    """
    T, R, _, _ = tf3d.affines.decompose(pose_mat)
    q = tf3d.quaternions.mat2quat(R)
    pose = Pose()
    pose.position.x = float(T[0])
    pose.position.y = float(T[1])
    pose.position.z = float(T[2])
    pose.orientation.x = float(q[1])
    pose.orientation.y = float(q[2])
    pose.orientation.z = float(q[3])
    pose.orientation.w = float(q[0])
    return pose


def look_at(pos_from: ArrayLike, pos_to: ArrayLike,
            dir_up: ArrayLike = (1.0, 0.0, 0.0)) -> np.ndarray:
    """Compute the orientation of a frame that looks from one point to another.

    The frame's z axis points from pos_from to pos_to. The inputs are not
    modified.

    Args:
        pos_from: Position of the viewer as [x, y, z].
        pos_to: Position being looked at as [x, y, z].
        dir_up: Approximate up direction. It does not need to be normalized
            and must not be parallel to the viewing direction.

    Returns:
        The orientation as a quaternion [qx, qy, qz, qw].
    """
    fwd_vec = np.asarray(pos_to, dtype=float) - np.asarray(pos_from, dtype=float)
    fwd_vec = fwd_vec / np.linalg.norm(fwd_vec)
    up = np.asarray(dir_up, dtype=float)
    up = up / np.linalg.norm(up)
    right_vec = np.cross(fwd_vec, up)
    up_vec = np.cross(right_vec, fwd_vec)

    rotmat = np.eye(3)
    rotmat[:, 0] = right_vec
    rotmat[:, 1] = -up_vec
    rotmat[:, 2] = fwd_vec
    quat = tf3d.quaternions.mat2quat(rotmat)
    return np.array([quat[1], quat[2], quat[3], quat[0]])


def pose_np_to_transform(pose_np: np.ndarray, source_frame: str, target_frame: str,
                         stamp: TimeMsg) -> TransformStamped:
    """Convert a native pose to a TransformStamped message.

    Args:
        pose_np: Pose of source_frame in target_frame as
            [x, y, z, qx, qy, qz, qw].
        source_frame: Child frame of the transform.
        target_frame: Parent frame of the transform.
        stamp: Timestamp as a builtin_interfaces Time message.

    Returns:
        The transform message.
    """
    transform = TransformStamped()
    transform.header.frame_id = target_frame
    transform.child_frame_id = source_frame
    transform.header.stamp = stamp
    transform.transform.translation.x = pose_np[0]
    transform.transform.translation.y = pose_np[1]
    transform.transform.translation.z = pose_np[2]
    transform.transform.rotation.x = pose_np[3]
    transform.transform.rotation.y = pose_np[4]
    transform.transform.rotation.z = pose_np[5]
    transform.transform.rotation.w = pose_np[6]
    return transform


def pose_to_pose_np(pose: Pose) -> np.ndarray:
    """Convert a geometry_msgs Pose to a native pose.

    Args:
        pose: Pose message.

    Returns:
        The pose as [x, y, z, qx, qy, qz, qw].
    """
    return np.array([pose.position.x, pose.position.y, pose.position.z,
                     pose.orientation.x, pose.orientation.y, pose.orientation.z,
                     pose.orientation.w])


def pose_np_to_pose(pose_np: np.ndarray) -> Pose:
    """Convert a native pose to a geometry_msgs Pose.

    Args:
        pose_np: Pose as [x, y, z, qx, qy, qz, qw].

    Returns:
        The pose message.
    """
    pose = Pose()
    pose.position.x = float(pose_np[0])
    pose.position.y = float(pose_np[1])
    pose.position.z = float(pose_np[2])
    pose.orientation.x = float(pose_np[3])
    pose.orientation.y = float(pose_np[4])
    pose.orientation.z = float(pose_np[5])
    pose.orientation.w = float(pose_np[6])
    return pose


def pose_np_to_pose_stamped(pose_np: np.ndarray, frame_id: str,
                            stamp: TimeMsg | None = None) -> PoseStamped:
    """Convert a native pose to a PoseStamped message.

    Args:
        pose_np: Pose as [x, y, z, qx, qy, qz, qw].
        frame_id: Frame the pose is expressed in.
        stamp: Timestamp as a builtin_interfaces Time message. If None, the
            header stamp is left at its default value.

    Returns:
        The pose message.
    """
    pose_st = PoseStamped()
    pose_st.header.frame_id = frame_id
    if stamp is not None:
        pose_st.header.stamp = stamp
    pose_st.pose = pose_np_to_pose(pose_np)
    return pose_st


def transform_to_pose_np(transform: TransformStamped) -> np.ndarray:
    """Convert a TransformStamped message to a native pose.

    Args:
        transform: Transform message.

    Returns:
        The pose as [x, y, z, qx, qy, qz, qw].
    """
    return np.array([transform.transform.translation.x,
                     transform.transform.translation.y,
                     transform.transform.translation.z,
                     transform.transform.rotation.x,
                     transform.transform.rotation.y,
                     transform.transform.rotation.z,
                     transform.transform.rotation.w])


def transform_to_pose(transform: TransformStamped) -> PoseStamped:
    """Convert a TransformStamped message to a PoseStamped message.

    Args:
        transform: Transform message.

    Returns:
        A PoseStamped with the transform's frame_id and its translation and
        rotation. The header stamp is not copied.
    """
    pose_stamped = PoseStamped()
    pose_stamped.pose.position = transform.transform.translation
    pose_stamped.pose.orientation = transform.transform.rotation
    pose_stamped.header.frame_id = transform.header.frame_id
    return pose_stamped


def transform_to_mat(transform: TransformStamped) -> np.ndarray:
    """Convert a TransformStamped message to a 4x4 homogeneous matrix.

    Args:
        transform: Transform message.

    Returns:
        The 4x4 transformation matrix.
    """
    pose_q = [transform.transform.rotation.w,
              transform.transform.rotation.x,
              transform.transform.rotation.y,
              transform.transform.rotation.z]
    return tf3d.affines.compose(T=[transform.transform.translation.x,
                                   transform.transform.translation.y,
                                   transform.transform.translation.z],
                                R=tf3d.quaternions.quat2mat(pose_q),
                                S=np.zeros(3),
                                Z=np.ones(3))


def wrench_to_np(wrench: WrenchStamped) -> np.ndarray:
    """Convert a WrenchStamped message to a numpy array.

    Args:
        wrench: Wrench message.

    Returns:
        The wrench as [fx, fy, fz, tx, ty, tz].
    """
    return np.array([wrench.wrench.force.x,
                     wrench.wrench.force.y,
                     wrench.wrench.force.z,
                     wrench.wrench.torque.x,
                     wrench.wrench.torque.y,
                     wrench.wrench.torque.z])


def transform_wrench(wrench_stamped: WrenchStamped,
                     target_frame: str,
                     tf_buffer: tf2_ros.Buffer) -> WrenchStamped:
    """Express a wrench in another frame.

    Wrenches and twists transform with the same adjoint, so the wrench is
    converted to a twist and back to avoid duplicating the math.

    Args:
        wrench_stamped: Wrench to transform.
        target_frame: Frame to express the wrench in.
        tf_buffer: ROS tf buffer used to look up the frame transform.

    Returns:
        The transformed wrench.

    Raises:
        tf2_ros.TransformException: If the transform cannot be looked up.
    """
    twist = TwistStamped()
    twist.header = wrench_stamped.header
    twist.twist.linear.x = wrench_stamped.wrench.force.x
    twist.twist.linear.y = wrench_stamped.wrench.force.y
    twist.twist.linear.z = wrench_stamped.wrench.force.z
    twist.twist.angular.x = wrench_stamped.wrench.torque.x
    twist.twist.angular.y = wrench_stamped.wrench.torque.y
    twist.twist.angular.z = wrench_stamped.wrench.torque.z

    twist_out = transform_twist(twist, target_frame, tf_buffer)

    wrench_out = WrenchStamped()
    wrench_out.header = twist_out.header
    wrench_out.wrench.force = twist_out.twist.linear
    wrench_out.wrench.torque = twist_out.twist.angular
    return wrench_out


def transform_twist(twist_stamped: TwistStamped,
                    target_frame: str,
                    tf_buffer: tf2_ros.Buffer) -> TwistStamped:
    """Express a twist in another frame.

    See https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-3-2-twists-part-2-of-2/

    Args:
        twist_stamped: Twist to transform, expressed in its header frame.
        target_frame: Frame to express the twist in.
        tf_buffer: ROS tf buffer used to look up the frame transform.

    Returns:
        The transformed twist, expressed in target_frame.

    Raises:
        tf2_ros.TransformException: If the transform cannot be looked up.
    """
    twist_in_np = np.array([twist_stamped.twist.linear.x,
                            twist_stamped.twist.linear.y,
                            twist_stamped.twist.linear.z,
                            twist_stamped.twist.angular.x,
                            twist_stamped.twist.angular.y,
                            twist_stamped.twist.angular.z])

    transform = pose_np_to_mat(
        transform_to_pose_np(
            tf_buffer.lookup_transform(target_frame,
                                       twist_stamped.header.frame_id,
                                       Time(),
                                       Duration(seconds=0.1))))

    # 6x6 adjoint matrix of the transform.
    ad_transform = np.zeros((6, 6))
    ad_transform[0:3, 0:3] = transform[0:3, 0:3]
    ad_transform[3:, 3:] = transform[0:3, 0:3]

    p = transform[0:3, 3]
    bracket_p = np.array([[0, -p[2], p[1]],
                          [p[2], 0, -p[0]],
                          [-p[1], p[0], 0]])
    ad_transform[3:, 0:3] = bracket_p @ transform[0:3, 0:3]

    twist_out_np = ad_transform @ twist_in_np

    twist_out = TwistStamped()
    twist_out.header.frame_id = target_frame
    twist_out.header.stamp = twist_stamped.header.stamp
    twist_out.twist.linear.x = twist_out_np[0]
    twist_out.twist.linear.y = twist_out_np[1]
    twist_out.twist.linear.z = twist_out_np[2]
    twist_out.twist.angular.x = twist_out_np[3]
    twist_out.twist.angular.y = twist_out_np[4]
    twist_out.twist.angular.z = twist_out_np[5]
    return twist_out


def transform_points_np(points: np.ndarray, transform_np: np.ndarray) -> np.ndarray | None:
    """Apply a native pose to a set of 3D points.

    Args:
        points: Points as an Nx3 or Nx4 array. Homogeneous Nx4 input is used
            as is.
        transform_np: Transform as [x, y, z, qx, qy, qz, qw].

    Returns:
        The transformed points as an Nx3 array, or None if the point array
        has an invalid shape.
    """
    mat = pose_np_to_mat(transform_np)
    if points.shape[1] == 3:
        points_h = np.hstack((points, np.ones((len(points), 1))))
    elif points.shape[1] == 4:
        points_h = points
    else:
        _LOGGER.error("transform_points_np() failed. Invalid point dimensions. "
                      "Expected Nx3 or Nx4 array.")
        return None
    res = points_h @ mat.T
    # Return a copy. A view of the transformed array may not be contiguous
    # in memory, which breaks downstream code such as OpenCV functions.
    return np.copy(res[:, 0:3])


def transform_points(points: np.ndarray,
                     source_frame: str, target_frame: str,
                     tf_buffer: tf2_ros.Buffer) -> np.ndarray | None:
    """Transform a set of 3D points from one frame to another.

    Args:
        points: Points as an Nx3 or Nx4 array, expressed in source_frame.
        source_frame: Frame the points are expressed in.
        target_frame: Frame to transform the points into.
        tf_buffer: ROS tf buffer used to look up the frame transform.

    Returns:
        The transformed points as an Nx3 array, or None if the transform or
        the point array is invalid.
    """
    transform_np = get_frame_pose_np(target_frame, source_frame, tf_buffer)
    if transform_np is None:
        _LOGGER.warning(f"transform_points() failed. {source_frame} => {target_frame} "
                        "unavailable.")
        return None
    return transform_points_np(points, transform_np)


def pointcloud_np2_pointcloud_msg(points: np.ndarray,
                                  points_frame_id: str,
                                  stamp: Time = Time(seconds=0, nanoseconds=0)) -> PointCloud2:
    """Convert an Nx3 array of points to a PointCloud2 message.

    Args:
        points: Points as an Nx3 array. Values are stored as float32.
        points_frame_id: Frame the points are expressed in.
        stamp: Timestamp of the cloud.

    Returns:
        The PointCloud2 message with x, y and z float32 fields.
    """
    pc_msg = PointCloud2()
    pc_msg.data = points.astype(np.float32).tobytes()
    pc_msg.header.frame_id = points_frame_id
    pc_msg.header.stamp = stamp.to_msg()

    for name, offset in (("x", 0), ("y", 4), ("z", 8)):
        pc_msg.fields.append(PointField(name=name, offset=offset,
                                        datatype=PointField.FLOAT32, count=1))

    pc_msg.point_step = 12
    pc_msg.row_step = len(points) * pc_msg.point_step
    pc_msg.height = 1
    pc_msg.width = len(points)

    return pc_msg


def average_poses_np(pose_nps: np.ndarray) -> np.ndarray:
    """Average a set of poses.

    The position is the mean of the positions. The orientation is the
    eigenvector of the largest eigenvalue of the quaternion outer-product
    matrix, which is the standard method for averaging quaternions.
    See https://stackoverflow.com/questions/12374087/average-of-multiple-quaternions

    Args:
        pose_nps: Nx7 array with one pose per row, each as
            [x, y, z, qx, qy, qz, qw].

    Returns:
        The average pose as [x, y, z, qx, qy, qz, qw].
    """
    pose_np = np.zeros(7)

    pose_np[0:3] = np.mean(pose_nps[:, 0:3], axis=0)

    # The eigenvalue method only works if w is moved to the front of each
    # quaternion. Each quaternion is weighted equally.
    quats = pose_nps[:, 3:][:, [3, 0, 1, 2]] * (1.0 / pose_np.shape[0])
    eigvals, eigvec = np.linalg.eigh(np.transpose(quats) @ quats)
    q_avg = eigvec[:, np.argmax(eigvals)] / np.linalg.norm(eigvec[:, np.argmax(eigvals)])
    pose_np[3:] = np.array([q_avg[1], q_avg[2], q_avg[3], q_avg[0]])
    return pose_np


def interpolate_poses_np(pose1: np.ndarray, pose2: np.ndarray, fac: float = 0.5) -> np.ndarray:
    """Interpolate between two poses.

    The position is interpolated linearly and the orientation with slerp.

    Args:
        pose1: First pose as [x, y, z, qx, qy, qz, qw].
        pose2: Second pose as [x, y, z, qx, qy, qz, qw].
        fac: Interpolation factor. Values are clipped to [0, 1]. 0 returns
            pose1 and 1 returns pose2.

    Returns:
        The interpolated pose as [x, y, z, qx, qy, qz, qw].
    """
    res = np.zeros(7)
    fac = np.clip(fac, 0, 1)
    res[0:3] = pose1[0:3] * fac + pose2[0:3] * (1 - fac)
    res[3:] = qslerp(pose1[3:], pose2[3:], fac, shortest=True)
    return res


def qslerp(q0: np.ndarray, q1: np.ndarray, s: float, shortest: bool = False) -> np.ndarray:
    """Spherical linear interpolation between two quaternions.

    Adapted from the MIT-licensed spatialmath-python library (see NOTICE):
    https://petercorke.github.io/spatialmath-python/_modules/spatialmath/base/quaternions.html

    Args:
        q0: Initial quaternion.
        q1: Final quaternion.
        s: Interpolation factor in [0, 1]. 0 returns q0 and 1 returns q1.
        shortest: Interpolate along the shortest arc. Flips the sign of q0 if
            needed.

    Returns:
        The interpolated quaternion.

    Raises:
        ValueError: If s is outside [0, 1].
    """
    _eps = np.finfo(np.float64).eps

    if not 0 <= s <= 1:
        raise ValueError("s must be in the interval [0,1]")

    if s == 0:
        return q0
    if s == 1:
        return q1

    dotprod = np.dot(q0, q1)

    # A negative dot product means the quaternions have opposite handedness,
    # so slerp would take the long path. Reversing q0 fixes that.
    if shortest and dotprod < 0:
        q0 = -q0
        dotprod = -dotprod

    dotprod = np.clip(dotprod, -1, 1)
    theta = np.arccos(dotprod)
    if abs(theta) > 10 * _eps:
        s0 = np.sin((1 - s) * theta)
        s1 = np.sin(s * theta)
        return ((q0 * s0) + (q1 * s1)) / np.sin(theta)
    # The quaternions are identical.
    return q0


def angle_from_two_quats(q1: ArrayLike, q2: ArrayLike) -> float:
    """Compute the rotation angle between two orientations.

    Args:
        q1: First quaternion as [qx, qy, qz, qw].
        q2: Second quaternion as [qx, qy, qz, qw].

    Returns:
        The angle of the rotation from q1 to q2, in radians, in [0, pi].
    """
    start_basis = tf3d.quaternions.quat2mat([q1[3], q1[0], q1[1], q1[2]])
    end_basis = tf3d.quaternions.quat2mat([q2[3], q2[0], q2[1], q2[2]])

    rot_diff = np.matmul(start_basis.T, end_basis)
    _, angle = tf3d.axangles.mat2axangle(rot_diff)
    return angle


def twist_from_pose_np_diff(pose_ini: np.ndarray, pose_dst: np.ndarray) -> np.ndarray:
    """Compute the 6D twist that moves one pose to another.

    Args:
        pose_ini: Initial pose as [x, y, z, qx, qy, qz, qw].
        pose_dst: Destination pose as [x, y, z, qx, qy, qz, qw].

    Returns:
        The twist as [vx, vy, vz, wx, wy, wz]. The linear part is the
        position difference. The angular part is the rotation vector
        (axis * angle) that rotates pose_ini to pose_dst, in the reference
        frame of the poses.
    """
    res = np.zeros(6)
    res[0:3] = pose_dst[0:3] - pose_ini[0:3]

    start_basis = tf3d.quaternions.quat2mat([pose_ini[6], pose_ini[3], pose_ini[4], pose_ini[5]])
    end_basis = tf3d.quaternions.quat2mat([pose_dst[6], pose_dst[3], pose_dst[4], pose_dst[5]])

    rot_diff = np.matmul(start_basis.T, end_basis)
    axis, angle = tf3d.axangles.mat2axangle(rot_diff)
    axis = np.matmul(start_basis[0:3, 0:3], axis)

    res[3:] = axis * angle
    return res


def quat_to_rpy(q: ArrayLike) -> np.ndarray:
    """Convert a quaternion to roll, pitch and yaw.

    Args:
        q: Quaternion as [qx, qy, qz, qw].

    Returns:
        [roll, pitch, yaw] in radians, using the static XYZ convention of
        transforms3d.
    """
    return tf3d.euler.quat2euler([q[3], q[0], q[1], q[2]])


def rpy_to_quat(rpy: ArrayLike) -> np.ndarray:
    """Convert roll, pitch and yaw to a quaternion.

    Args:
        rpy: [roll, pitch, yaw] in radians, using the static XYZ convention of
            transforms3d.

    Returns:
        The quaternion as [qx, qy, qz, qw].
    """
    q = tf3d.euler.euler2quat(rpy[0], rpy[1], rpy[2])
    return np.array([q[1], q[2], q[3], q[0]])


def format_pose_np(pose_np: np.ndarray | None, sep: str = ", ") -> str:
    """Format a native pose for display.

    Args:
        pose_np: Pose as [x, y, z, qx, qy, qz, qw], or None.
        sep: Separator between the displayed values.

    Returns:
        The position in meters and the roll, pitch and yaw in degrees, as a
        string. Returns a description instead of values if the pose is None
        or contains NaN.
    """
    if pose_np is None:
        return "pose is None"

    if np.any(np.isnan(pose_np)):
        return str(pose_np)

    rpy = np.rad2deg(tf3d.euler.quat2euler([pose_np[6], pose_np[3], pose_np[4], pose_np[5]]))
    return (f"[{pose_np[0]:7.3f}{sep}{pose_np[1]:7.3f}{sep}{pose_np[2]:7.3f}"
            f"{sep}{rpy[0]:8.3f}{sep}{rpy[1]:8.3f}{sep}{rpy[2]:8.3f}]")


def SE3_inverse(mat: np.ndarray) -> np.ndarray:
    """Invert a rigid-body transformation.

    Args:
        mat: 4x4 SE(3) transformation matrix.

    Returns:
        The inverse 4x4 transformation matrix.
    """
    R = mat[:3, :3]
    t = mat[:3, 3]
    R_inv = R.T
    t_inv = -R_inv @ t
    return np.vstack((np.hstack((R_inv, t_inv.reshape(-1, 1))), np.array([0, 0, 0, 1])))
