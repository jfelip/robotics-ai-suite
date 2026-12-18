# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""RViz markers of the placement areas and of the detected objects and their grasps."""

from rclpy.publisher import Publisher
from visualization_msgs.msg import Marker, MarkerArray

from object_manipulation_primitives.catalog.models import (
    EndEffectorProfile,
    ObjectDefinition,
    Pose,
)
from object_manipulation_primitives.coordinator.perception import Detection
from object_manipulation_primitives.coordinator.placement_areas import PlacementArea
from object_manipulation_primitives.visualization.markers import (
    MarkerOptions,
    build_object_markers,
    build_placement_area_markers,
)


def area_markers(areas: dict[str, PlacementArea], frame_id: str, stamp) -> list[Marker]:
    """Return the outline markers of every placement area."""
    markers = []
    for area in areas.values():
        markers.extend(build_placement_area_markers(
            area.name, Pose(position=area.center.position), frame_id, area.size_xy,
            area.color_rgba, stamp))
    return markers


def detection_markers(
    definition: ObjectDefinition,
    detection: Detection,
    frame_id: str,
    stamp,
    *,
    profile: str,
    grasp_ids: tuple[str, ...] | None,
    end_effector: EndEffectorProfile | None = None,
) -> list[Marker]:
    """Return the markers of one detection.

    Args:
        definition: Catalog object of the detection.
        detection: Detected track.
        frame_id: Frame of the detection pose.
        stamp: Header stamp of the markers.
        profile: End-effector profile of the drawn grasps.
        grasp_ids: Grasps of the selected detection, best first; ``None`` for a
            detection that is not selected, which shows only its footprint and label.
    """
    selected = grasp_ids is not None
    options = MarkerOptions(
        show_bounding_box=selected,
        show_bounding_box_base=True,
        show_object_frame=False,
        show_grasp_frames=selected,
        show_pregrasp=selected,
        show_retreat=selected,
        show_gripper_width=selected,
        show_gripper_mesh=selected,
    )
    return build_object_markers(
        definition, detection.pose, frame_id, stamp, options=options, profile=profile,
        end_effector=end_effector,
        grasp_ids=grasp_ids or (), highlight_grasp_id=grasp_ids[0] if grasp_ids else None,
        marker_namespace=f'object_grasps/{detection.key}')


class SceneMarkerPublisher:
    """Publish full marker snapshots and delete the markers that disappeared."""

    def __init__(self, publisher: Publisher) -> None:
        """Wrap a transient-local ``MarkerArray`` publisher."""
        self._publisher = publisher
        self._published: set[tuple[str, int]] = set()

    def publish(self, markers: list[Marker]) -> None:
        """Publish ``markers`` and a delete for every previously published marker not in it."""
        current = {(marker.ns, marker.id) for marker in markers}
        stale = [
            Marker(ns=namespace, id=marker_id, action=Marker.DELETE)
            for namespace, marker_id in self._published - current
        ]
        self._publisher.publish(MarkerArray(markers=[*stale, *markers]))
        self._published = current
