# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Deterministic RViz markers for object and grasp definitions."""

import zlib
from dataclasses import dataclass

import numpy as np
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker

from object_manipulation_primitives.catalog.models import (
    EndEffectorProfile,
    GraspDefinition,
    ObjectDefinition,
    Pose,
)
from object_manipulation_primitives.geometry.transforms import compose, pose_matrix, pregrasp_pose
from object_manipulation_primitives.visualization.umi_gripper import mesh_marker, umi_mesh_parts


@dataclass(frozen=True)
class MarkerOptions:
    """Visual layers and dimensions for one marker build."""

    axis_length_m: float = 0.05
    axis_shaft_m: float = 0.004
    path_shaft_m: float = 0.006
    text_height_m: float = 0.025
    bounding_box_alpha: float = 0.25
    bounding_box_color: tuple[float, float, float] = (0.20, 0.65, 0.95)
    bounding_box_base_color: tuple[float, float, float] = (0.95, 0.65, 0.12)
    show_bounding_box: bool = True
    show_bounding_box_base: bool = False
    show_object_frame: bool = True
    show_grasp_frames: bool = True
    show_pregrasp: bool = True
    show_retreat: bool = True
    show_gripper_width: bool = True
    show_gripper_mesh: bool = True
    show_labels: bool = True


def stable_marker_id(namespace: str, key: str) -> int:
    """Return a deterministic positive int32 marker ID."""
    return zlib.crc32(f'{namespace}/{key}'.encode()) & 0x7FFFFFFF


def _color(red: float, green: float, blue: float, alpha: float = 1.0) -> ColorRGBA:
    return ColorRGBA(r=red, g=green, b=blue, a=alpha)


def _point(values) -> Point:
    return Point(x=float(values[0]), y=float(values[1]), z=float(values[2]))


def _set_pose(marker: Marker, pose: Pose) -> None:
    marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = pose.position
    (
        marker.pose.orientation.x,
        marker.pose.orientation.y,
        marker.pose.orientation.z,
        marker.pose.orientation.w,
    ) = pose.orientation_xyzw


def _base_marker(
    frame_id: str,
    namespace: str,
    key: str,
    marker_type: int,
    stamp,
) -> Marker:
    marker = Marker()
    marker.header.frame_id = frame_id
    marker.header.stamp = stamp
    marker.ns = namespace
    marker.id = stable_marker_id(namespace, key)
    marker.type = marker_type
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    return marker


def _axis_markers(
    frame_id: str,
    namespace: str,
    key: str,
    pose: Pose,
    options: MarkerOptions,
    stamp,
    alpha: float = 1.0,
    color_override: ColorRGBA | None = None,
) -> list[Marker]:
    origin = np.asarray(pose.position)
    rotation = pose_matrix(pose)[:3, :3]
    colors = (
        _color(0.90, 0.15, 0.12, alpha),
        _color(0.12, 0.75, 0.24, alpha),
        _color(0.12, 0.35, 0.95, alpha),
    )
    markers = []
    for axis_index, axis_name in enumerate(('x', 'y', 'z')):
        marker = _base_marker(
            frame_id,
            namespace,
            f'{key}/axis_{axis_name}',
            Marker.ARROW,
            stamp,
        )
        endpoint = origin + rotation[:, axis_index] * options.axis_length_m
        marker.points = [_point(origin), _point(endpoint)]
        marker.scale.x = options.axis_shaft_m
        marker.scale.y = options.axis_shaft_m * 2.0
        marker.scale.z = options.axis_shaft_m * 2.0
        marker.color = color_override or colors[axis_index]
        markers.append(marker)
    return markers


def _path_marker(
    frame_id: str,
    namespace: str,
    key: str,
    start: Pose,
    end: Pose,
    color: ColorRGBA,
    options: MarkerOptions,
    stamp,
) -> Marker:
    marker = _base_marker(frame_id, namespace, key, Marker.ARROW, stamp)
    marker.points = [_point(start.position), _point(end.position)]
    marker.scale.x = options.path_shaft_m
    marker.scale.y = options.path_shaft_m * 2.2
    marker.scale.z = options.path_shaft_m * 2.2
    marker.color = color
    return marker


def _gripper_markers(
    frame_id: str,
    namespace: str,
    key: str,
    grasp_pose: Pose,
    width_m: float,
    color: ColorRGBA,
    options: MarkerOptions,
    stamp,
) -> list[Marker]:
    markers = []
    finger_size = max(options.axis_shaft_m * 2.0, 0.006)
    for side, offset in (('left', width_m / 2.0), ('right', -width_m / 2.0)):
        finger_pose = compose(
            grasp_pose,
            Pose(position=(0.0, offset, 0.0)),
        )
        marker = _base_marker(
            frame_id,
            namespace,
            f'{key}/finger_{side}',
            Marker.CUBE,
            stamp,
        )
        _set_pose(marker, finger_pose)
        marker.scale.x = finger_size * 2.5
        marker.scale.y = finger_size
        marker.scale.z = finger_size * 3.0
        marker.color = color
        markers.append(marker)
    return markers


def _bounding_box_wire_marker(
    frame_id: str,
    namespace: str,
    pose: Pose,
    size_m,
    stamp,
    color: tuple[float, float, float],
) -> Marker:
    marker = _base_marker(
        frame_id,
        namespace,
        'bounding_box_wire',
        Marker.LINE_LIST,
        stamp,
    )
    _set_pose(marker, pose)
    half_x, half_y, half_z = (value / 2.0 for value in size_m)
    corners = (
        (-half_x, -half_y, -half_z),
        (half_x, -half_y, -half_z),
        (half_x, half_y, -half_z),
        (-half_x, half_y, -half_z),
        (-half_x, -half_y, half_z),
        (half_x, -half_y, half_z),
        (half_x, half_y, half_z),
        (-half_x, half_y, half_z),
    )
    edges = (
        (0, 1),
        (1, 2),
        (2, 3),
        (3, 0),
        (4, 5),
        (5, 6),
        (6, 7),
        (7, 4),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    )
    marker.points = [
        _point(corners[index])
        for edge in edges
        for index in edge
    ]
    marker.scale.x = 0.0025
    marker.color = _color(*color, 0.95)
    return marker


def _bounding_box_base_marker(
    frame_id: str,
    namespace: str,
    pose: Pose,
    size_m,
    stamp,
    color: tuple[float, float, float],
) -> Marker:
    """Build the rectangular footprint of a bounding box's lower face."""
    marker = _base_marker(
        frame_id,
        namespace,
        'bounding_box_base',
        Marker.LINE_STRIP,
        stamp,
    )
    _set_pose(marker, pose)
    half_x, half_y = float(size_m[0]) / 2.0, float(size_m[1]) / 2.0
    marker.points = [
        _point((-half_x, -half_y, 0.0)),
        _point((half_x, -half_y, 0.0)),
        _point((half_x, half_y, 0.0)),
        _point((-half_x, half_y, 0.0)),
        _point((-half_x, -half_y, 0.0)),
    ]
    marker.scale.x = 0.004
    marker.color = _color(*color, 0.95)
    return marker


def _object_body_markers(
    definition: ObjectDefinition,
    object_pose: Pose,
    frame_id: str,
    namespace: str,
    stamp,
    options: MarkerOptions,
) -> list[Marker]:
    """Build the bounding box, footprint, frame and label markers of one object."""
    box_pose = compose(object_pose, definition.bounding_box.center)
    size_m = definition.bounding_box.size_m
    markers = []
    if options.show_bounding_box:
        box = _base_marker(frame_id, namespace, 'bounding_box', Marker.CUBE, stamp)
        _set_pose(box, box_pose)
        box.scale.x, box.scale.y, box.scale.z = size_m
        box.color = _color(*options.bounding_box_color, options.bounding_box_alpha)
        markers.append(box)
        markers.append(_bounding_box_wire_marker(
            frame_id, namespace, box_pose, size_m, stamp, options.bounding_box_color))
    if options.show_bounding_box_base:
        markers.append(_bounding_box_base_marker(
            frame_id, namespace, box_pose, size_m, stamp, options.bounding_box_base_color))
    if options.show_object_frame:
        markers.extend(_axis_markers(frame_id, namespace, 'object', object_pose, options, stamp))
    if options.show_labels:
        label = _base_marker(frame_id, namespace, 'object_label', Marker.TEXT_VIEW_FACING, stamp)
        label.pose.position.x, label.pose.position.y, label.pose.position.z = box_pose.position
        label.scale.z = options.text_height_m
        label.color = _color(0.90, 0.95, 1.0)
        label.text = definition.object_id
        markers.append(label)
    return markers


def build_object_markers(
    definition: ObjectDefinition,
    object_pose: Pose,
    frame_id: str,
    stamp,
    *,
    options: MarkerOptions | None = None,
    profile: str | None = None,
    end_effector: EndEffectorProfile | None = None,
    grasp_ids: tuple[str, ...] | None = None,
    highlight_grasp_id: str | None = None,
    marker_namespace: str | None = None,
) -> list[Marker]:
    """Build the enabled markers of one object and of its matching grasps.

    Args:
        definition: Catalog object.
        object_pose: Object pose in ``frame_id``.
        frame_id: Frame of the markers.
        stamp: Header stamp of the markers.
        options: Visual layers and dimensions; the defaults when ``None``.
        profile: Only draw grasps of this end-effector profile.
        grasp_ids: Only draw these grasps; all grasps when ``None``.
        highlight_grasp_id: Grasp drawn as selected.
        marker_namespace: Marker namespace; ``object_grasps/<object_id>`` by default.

    Returns:
        The markers, with unique namespace and ID pairs.
    """
    namespace = marker_namespace or f'object_grasps/{definition.object_id}'
    options = options or MarkerOptions()
    markers = _object_body_markers(
        definition, object_pose, frame_id, namespace, stamp, options)
    for grasp in definition.grasps:
        if profile and profile != grasp.end_effector_profile:
            continue
        if grasp_ids is not None and grasp.grasp_id not in grasp_ids:
            continue
        markers.extend(build_grasp_markers(
            definition, grasp, object_pose, frame_id, stamp, options=options,
            end_effector=end_effector,
            selected=highlight_grasp_id == grasp.grasp_id, namespace=namespace))
    ids = [(marker.ns, marker.id) for marker in markers]
    if len(ids) != len(set(ids)):
        raise ValueError(f'Marker ID collision for object {definition.object_id}')
    return markers


def build_placement_area_markers(
    name: str,
    pose: Pose,
    frame_id: str,
    size_m: tuple[float, float],
    color: tuple[float, float, float, float],
    stamp,
) -> list[Marker]:
    """Build four line markers outlining one placement area."""
    if len(size_m) != 2 or len(color) != 4:
        raise ValueError('Placement area size and color must have 2 and 4 values')
    half_x, half_y = float(size_m[0]) / 2.0, float(size_m[1]) / 2.0
    corners = (
        (-half_x, -half_y, 0.0),
        (half_x, -half_y, 0.0),
        (half_x, half_y, 0.0),
        (-half_x, half_y, 0.0),
    )
    markers = []
    for index, (start, end) in enumerate(
        zip(corners, corners[1:] + corners[:1], strict=True)
    ):
        marker = _base_marker(
            frame_id,
            'placement_areas',
            f'{name}/line_{index}',
            Marker.LINE_LIST,
            stamp,
        )
        _set_pose(marker, pose)
        marker.points = [_point(start), _point(end)]
        marker.scale.x = 0.004
        marker.color = _color(*color)
        markers.append(marker)
    return markers


def build_grasp_markers(
    definition: ObjectDefinition,
    grasp: GraspDefinition,
    object_pose: Pose,
    frame_id: str,
    stamp,
    *,
    options: MarkerOptions,
    end_effector: EndEffectorProfile | None = None,
    selected: bool = False,
    namespace: str | None = None,
) -> list[Marker]:
    """Build pose, path, width and label markers for one grasp."""
    namespace = namespace or f'object_grasps/{definition.object_id}'
    key = f'grasp/{grasp.grasp_id}'
    world_grasp = compose(object_pose, grasp.pose)
    object_pregrasp = pregrasp_pose(
        grasp.pose,
        grasp.approach_vector,
        grasp.pregrasp_distance_m,
    )
    object_retreat = pregrasp_pose(
        grasp.pose,
        grasp.approach_vector,
        grasp.retreat_distance_m,
    )
    world_pregrasp = compose(object_pose, object_pregrasp)
    world_retreat = compose(object_pose, object_retreat)
    alpha = 1.0 if selected else 0.5
    color = _color(0.45, 0.85, 1.0, alpha) if selected else _color(0.60, 0.63, 0.67, alpha)
    markers = []
    if options.show_grasp_frames:
        markers.extend(
            _axis_markers(
                frame_id,
                namespace,
                key,
                world_grasp,
                options,
                stamp,
                alpha,
                color_override=color,
            )
        )
    if options.show_pregrasp:
        markers.append(
            _path_marker(
                frame_id,
                namespace,
                f'{key}/approach',
                world_pregrasp,
                world_grasp,
                color,
                options,
                stamp,
            )
        )
        markers.extend(
            _axis_markers(
                frame_id,
                namespace,
                f'{key}/pregrasp',
                world_pregrasp,
                options,
                stamp,
                0.45,
                color_override=color,
            )
        )
    if options.show_retreat:
        markers.append(
            _path_marker(
                frame_id,
                namespace,
                f'{key}/retreat',
                world_grasp,
                world_retreat,
                color,
                options,
                stamp,
            )
        )
    if options.show_gripper_width:
        markers.extend(
            _gripper_markers(
                frame_id,
                namespace,
                key,
                world_grasp,
                grasp.gripper_width_m,
                color,
                options,
                stamp,
            )
        )
    if options.show_gripper_mesh:
        mesh_parts = ()
        if end_effector is not None and end_effector.base_mesh and end_effector.finger_mesh:
            mesh_parts = umi_mesh_parts(
                grasp.gripper_width_m,
                base_mesh=end_effector.base_mesh,
                finger_mesh=end_effector.finger_mesh,
                min_width_m=end_effector.min_width_m,
                max_width_m=end_effector.max_width_m,
            )
        elif grasp.end_effector_profile == 'panda_umi' and (
            end_effector is None
            or (end_effector.base_mesh is None and end_effector.finger_mesh is None)
        ):
            mesh_parts = umi_mesh_parts(
                grasp.gripper_width_m,
                min_width_m=0.0 if end_effector is None else end_effector.min_width_m,
                max_width_m=0.08 if end_effector is None else end_effector.max_width_m,
            )
        mesh_color = color
        for part in mesh_parts:
            marker = mesh_marker(
                part,
                compose(world_grasp, part.pose),
                mesh_color,
            )
            marker.header.frame_id = frame_id
            marker.header.stamp = stamp
            marker.ns = namespace
            marker.id = stable_marker_id(namespace, f'{key}/mesh/{part.name}')
            marker.action = Marker.ADD
            markers.append(marker)
    if options.show_labels:
        label = _base_marker(
            frame_id,
            namespace,
            f'{key}/label',
            Marker.TEXT_VIEW_FACING,
            stamp,
        )
        label.pose.position.x = world_grasp.position[0]
        label.pose.position.y = world_grasp.position[1]
        label.pose.position.z = world_grasp.position[2] + options.text_height_m
        label.scale.z = options.text_height_m * 0.75
        label.color = color
        quality = '-' if grasp.quality is None else f'{grasp.quality:.2f}'
        label.text = (
            f'{grasp.grasp_id}_[{"_".join(grasp.skills)}]\n'
            f'p={grasp.priority}_q={quality}_'
            f'w={grasp.gripper_width_m:.3f}m_{grasp.end_effector_profile}'
        )
        markers.append(label)
    return markers
