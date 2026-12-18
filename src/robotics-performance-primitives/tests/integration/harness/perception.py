# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Perception telemetry: calibration states, the ESDF field, semantic tracks."""

import threading
import time
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

# tsdf_esdf VoxelFlags (tsdf_esdf_cpu/include/tsdf_esdf/field/voxel_flags.hpp).
OBSERVED, UNSEEN, ROBOT_MASK, INVALID = 1 << 0, 1 << 1, 1 << 5, 1 << 6


def parse_calibration(message: Any) -> Dict[str, Dict[str, str]]:
    """Per-camera calibration status: ``{camera: {'state', 'mode', ...}}``."""
    cameras = {}
    for status in message.status:
        name = status.name.rsplit('/', 1)[-1]
        values = {item.key: item.value for item in status.values}
        values['state'] = status.message
        cameras[name] = values
    return cameras


@dataclass
class Grid:
    """Geometry of an ESDF product grid (x fastest, voxel centres at +0.5)."""

    nx: int
    ny: int
    nz: int
    voxel: float
    origin: np.ndarray
    frame_id: str

    def index(self, point: Sequence[float]) -> Optional[int]:
        """Linear voxel index of a point in the grid frame, or None outside."""
        cell = np.floor((np.asarray(point, float) - self.origin) / self.voxel).astype(int)
        if np.any(cell < 0) or cell[0] >= self.nx or cell[1] >= self.ny or cell[2] >= self.nz:
            return None
        return int(cell[0] + self.nx * (cell[1] + self.ny * cell[2]))

    def centres(self, indices: np.ndarray) -> np.ndarray:
        """Voxel centre points of linear indices."""
        z, rest = np.divmod(indices, self.nx * self.ny)
        y, x = np.divmod(rest, self.nx)
        return self.origin + (np.stack([x, y, z], axis=1) + 0.5) * self.voxel


def grid_of(product: Any) -> Grid:
    """Grid of an EsdfProduct message."""
    g = product.grid
    return Grid(int(g.nx), int(g.ny), int(g.nz), float(g.voxel_size_m),
                np.array([g.origin_m.x, g.origin_m.y, g.origin_m.z]), g.frame_id)


def valid_voxels(flags: np.ndarray) -> np.ndarray:
    """Observed voxels that are not unseen, robot-masked or invalid."""
    return ((flags & OBSERVED) != 0) & ((flags & (UNSEEN | ROBOT_MASK | INVALID)) == 0)


def occupied_in_box(grid: Grid, distances: np.ndarray, flags: np.ndarray,
                    low: Sequence[float], high: Sequence[float]) -> int:
    """Valid voxels at or inside a surface (distance <= 0) within an axis box."""
    candidates = np.flatnonzero(valid_voxels(flags) & (distances <= 0.0))
    if candidates.size == 0:
        return 0
    points = grid.centres(candidates)
    inside = np.all((points >= np.asarray(low)) & (points <= np.asarray(high)), axis=1)
    return int(inside.sum())


class EsdfMonitor:
    """Arrival times of /field/esdf, and the newest product for spatial checks."""

    def __init__(self, ros: Any, topic: str) -> None:
        from rclpy.qos import QoSProfile, ReliabilityPolicy  # noqa: PLC0415
        from tsdf_esdf_msgs.msg import EsdfProduct  # noqa: PLC0415
        self._lock = threading.Lock()
        self._latest = None
        self.stamps: List[Tuple[float, int]] = []
        ros.node.create_subscription(EsdfProduct, topic, self._on_product,
                                     QoSProfile(depth=2,
                                                reliability=ReliabilityPolicy.RELIABLE))

    def _on_product(self, message: Any) -> None:
        with self._lock:
            self._latest = message
            self.stamps.append((time.monotonic(), int(message.product_sequence)))

    def arrivals(self, start: float, end: float = float('inf')) -> List[float]:
        """Arrival times of products in [start, end)."""
        with self._lock:
            return [t for t, _ in self.stamps if start <= t < end]

    def latest(self) -> Optional[Any]:
        """The newest product."""
        with self._lock:
            return self._latest

    def occupied(self, low: Sequence[float], high: Sequence[float]) -> int:
        """Occupied valid voxels of the newest product inside a grid-frame box."""
        product = self.latest()
        if product is None:
            return 0
        return occupied_in_box(grid_of(product),
                               np.asarray(product.distances_m, dtype=np.float32),
                               np.asarray(product.flags, dtype=np.uint8), low, high)


@dataclass(frozen=True)
class Track:
    """The parts of a MultiviewObjectTrack the checks use."""

    track_id: int
    class_name: str
    state: int
    position: np.ndarray
    camera_ids: Tuple[str, ...]
    camera_point_counts: Tuple[int, ...]


def compact_tracks(message: Any) -> List[Track]:
    """Tracks of a MultiviewObjectTrackArray message."""
    tracks = []
    for track in message.tracks:
        hypothesis = track.latest_hypothesis
        median = hypothesis.visible_surface_geometric_median
        tracks.append(Track(int(track.track_id),
                            hypothesis.class_name or track.object_name,
                            int(track.track_state),
                            np.array([median.x, median.y, median.z]),
                            tuple(hypothesis.camera_ids),
                            tuple(int(n) for n in hypothesis.camera_point_counts)))
    return tracks


def class_of(body: str) -> str:
    """COCO class of a scene body: ``apple_1`` -> apple, ``teal_bowl`` -> bowl."""
    stem = body.rsplit('_', 1)[0] if body.rsplit('_', 1)[-1].isdigit() else body
    return stem.split('_')[-1]


def horizontal_distance(a: np.ndarray, b: np.ndarray) -> float:
    """Distance in the table plane (x, y).

    A track's position is the median of its visible surface, while a body's
    origin may be its bottom face or its centre, so heights do not compare.
    """
    return float(np.linalg.norm(np.asarray(a, float)[:2] - np.asarray(b, float)[:2]))


def match_tracks(tracks: Sequence[Track], objects: Dict[str, np.ndarray]
                 ) -> Dict[str, Tuple[Optional[Track], float]]:
    """Nearest same-class track of each object, each track used once.

    Pairs are taken by increasing horizontal distance, so the closest pairs
    win.

    Returns:
        ``{body: (track or None, distance)}``.
    """
    pairs = []
    for body, position in objects.items():
        for track in tracks:
            if track.class_name == class_of(body):
                pairs.append((horizontal_distance(track.position, position), body, track))
    pairs.sort(key=lambda item: item[0])
    matched: Dict[str, Tuple[Optional[Track], float]] = {
        b: (None, float('inf')) for b in objects}
    used = set()
    for distance, body, track in pairs:
        if matched[body][0] is None and track.track_id not in used:
            matched[body] = (track, distance)
            used.add(track.track_id)
    return matched
