# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Object detections from the multiview semantic tracker."""

import re
from collections import Counter
from collections.abc import Callable, Iterator
from dataclasses import dataclass

from geometry_msgs.msg import Pose as RosPose

from object_manipulation_primitives.catalog.catalog import Catalog
from object_manipulation_primitives.catalog.models import Pose

TRACK_KEY_PATTERN = re.compile(r'(.+?)__track_(\d+)')
INSTANCE_PATTERN = re.compile(r'(.+?)_(\d+)')


@dataclass(frozen=True)
class Detection:
    """One confirmed track: its key, its catalog object and its pose in the base frame."""

    key: str
    object_id: str
    pose: Pose
    received_at: float


def catalog_object_id(catalog: Catalog, name: str) -> str:
    """Map a perception or track name (``cup``, ``cup_2``, ``cup__track_7``) to a catalog ID."""
    try:
        return catalog.get_object(name).object_id
    except KeyError:
        match = TRACK_KEY_PATTERN.fullmatch(name) or INSTANCE_PATTERN.fullmatch(name)
        if match is None:
            raise
        return catalog.get_object(match.group(1)).object_id


def track_sort_key(track_key: str) -> tuple[int, str]:
    """Order track keys by numeric track ID; keys without one come last."""
    match = TRACK_KEY_PATTERN.fullmatch(track_key)
    if match is None:
        return (2**63 - 1, track_key)
    return (int(match.group(2)), track_key)


def _rejection(track) -> str | None:
    """Return why a track is not usable, or ``None`` when it is."""
    hypothesis = track.latest_hypothesis
    if track.track_state != track.CONFIRMED:
        return 'not_confirmed'
    if hypothesis.result_state not in (hypothesis.VALID_MEASURED, hypothesis.VALID_PARTIAL):
        return 'invalid_hypothesis'
    if not str(track.object_name or hypothesis.class_name).strip():
        return 'missing_name'
    if not hypothesis.base_aligned_frame_valid and not hypothesis.obb_valid:
        return 'invalid_obb'
    return None


def _pose(ros_pose: RosPose) -> Pose:
    position, orientation = ros_pose.position, ros_pose.orientation
    return Pose(
        position=(float(position.x), float(position.y), float(position.z)),
        orientation_xyzw=(
            float(orientation.x), float(orientation.y), float(orientation.z),
            float(orientation.w)),
    )


def parse_tracks(
    tracks,
    catalog: Catalog,
    transform: Callable[[RosPose], RosPose],
    received_at: float,
) -> tuple[dict[str, Detection], Counter]:
    """Return the usable tracks as detections, and the count of each rejection reason.

    Args:
        tracks: ``semantic_vision_msgs/MultiviewObjectTrack`` messages.
        catalog: Catalog the track names must map to.
        transform: Converts a pose of the message frame to the base frame.
        received_at: Reception time of the message, in seconds.
    """
    detections = {}
    rejections = Counter()
    for track in tracks:
        reason = _rejection(track)
        if reason is not None:
            rejections[reason] += 1
            continue
        hypothesis = track.latest_hypothesis
        ros_pose = (
            hypothesis.base_aligned_object_frame if hypothesis.base_aligned_frame_valid
            else hypothesis.visible_surface_obb_pose)
        try:
            object_id = catalog_object_id(
                catalog, str(track.object_name or hypothesis.class_name).strip())
            key = f'{object_id}__track_{track.track_id}'
            detections[key] = Detection(key, object_id, _pose(transform(ros_pose)), received_at)
        except (KeyError, ValueError):
            rejections['invalid_catalog_or_pose'] += 1
    return detections, rejections


class DetectedObjects:
    """Latest snapshot of the tracked objects in the base frame."""

    def __init__(self, timeout_sec: float) -> None:
        """Create an empty snapshot; detections older than ``timeout_sec`` are stale."""
        self._timeout_sec = timeout_sec
        self._detections: dict[str, Detection] = {}
        self.generation = 0

    def replace(self, detections: dict[str, Detection]) -> None:
        """Replace the snapshot with the detections of one tracker message."""
        self._detections = dict(detections)
        self.generation += 1

    def __iter__(self) -> Iterator[Detection]:
        """Iterate the detections ordered by key."""
        return iter(sorted(self._detections.values(), key=lambda detection: detection.key))

    def __bool__(self) -> bool:
        """Whether the snapshot holds any detection."""
        return bool(self._detections)

    def object_id(self, name: str) -> str:
        """Return the catalog object of a track key, or ``name`` itself."""
        detection = self._detections.get(name)
        return detection.object_id if detection is not None else name

    def fresh(self, now: float) -> Iterator[Detection]:
        """Iterate the detections received within the timeout."""
        return (
            detection for detection in self
            if now - detection.received_at <= self._timeout_sec)
