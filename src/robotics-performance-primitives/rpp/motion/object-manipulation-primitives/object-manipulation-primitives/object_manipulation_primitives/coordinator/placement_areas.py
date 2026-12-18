# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Placement areas: where the coordinator places objects and where clean-up sorts them."""

from collections.abc import Mapping
from dataclasses import dataclass
from math import isfinite, sqrt
from pathlib import Path
from typing import Any

import yaml

from object_manipulation_primitives.catalog.models import Pose
from object_manipulation_primitives.geometry.transforms import pose_distance


@dataclass(frozen=True)
class PlacementArea:
    """One rectangular area on a surface, with the gripper orientations allowed there."""

    name: str
    surface_poses: tuple[Pose, ...]
    placement_height_m: float
    pre_placement_height_m: float
    size_xy: tuple[float, float]
    color_rgba: tuple[float, float, float, float]
    objects: tuple[str, ...] = ()

    @property
    def center(self) -> Pose:
        """Return the area center on the surface, with the first allowed orientation."""
        return self.surface_poses[0]

    def contains(self, position: tuple[float, ...]) -> bool:
        """Return whether ``position`` lies within the area footprint."""
        center = self.center.position
        return (
            abs(position[0] - center[0]) <= self.size_xy[0] / 2.0
            and abs(position[1] - center[1]) <= self.size_xy[1] / 2.0
        )

    def placement_pose(self, reference: Pose | None) -> Pose:
        """Return the object placement pose closest in orientation to ``reference``.

        The pose is ``placement_height_m`` above the surface. Without a reference
        the first allowed orientation is used.
        """
        candidates = self.surface_poses
        if reference is not None:
            candidates = sorted(
                candidates,
                key=lambda pose: pose_distance(
                    pose, reference, translation_weight=0.0, rotation_weight=1.0))
        surface = candidates[0]
        x, y, z = surface.position
        return Pose(
            position=(x, y, z + self.placement_height_m),
            orientation_xyzw=surface.orientation_xyzw)


def load_placement_areas(path: Path) -> dict[str, PlacementArea]:
    """Load and validate the ``placement_areas`` list of a YAML file.

    Args:
        path: YAML file with a ``placement_areas`` list of one-key mappings
            (``- <name>: {...}``) or a mapping of names to areas.

    Returns:
        The areas by name, in file order.
    """
    root = yaml.safe_load(path.read_text(encoding='utf-8')) or {}
    entries = root.get('placement_areas', [])
    if isinstance(entries, Mapping):
        entries = [{name: values} for name, values in entries.items()]
    if not isinstance(entries, list):
        raise ValueError('placement_areas must be a list or dictionary')
    areas = {}
    for entry in entries:
        if not isinstance(entry, Mapping) or len(entry) != 1:
            raise ValueError('Each placement area must contain one named entry')
        name, values = next(iter(entry.items()))
        areas[str(name)] = _parse_area(str(name), values)
    if not areas:
        raise ValueError('placement_areas must contain at least one area')
    return areas


def _parse_area(name: str, values: Any) -> PlacementArea:
    if not isinstance(values, Mapping):
        raise ValueError(f'Placement area {name!r} must be a dictionary')
    position = values.get('position', values.get('center'))
    size = values.get('size_xy')
    color = values.get('color_rgba')
    if position is None or size is None or color is None:
        raise ValueError(f'Placement area {name!r} is missing geometry or color')
    orientations = values.get('orientations_xyzw', [[0.0, 0.0, 0.0, 1.0]])
    if not orientations:
        raise ValueError(f'Placement area {name!r} has no orientations')
    _check_footprint(name, size, color)
    return PlacementArea(
        name=name,
        surface_poses=tuple(_pose(name, position, orientation) for orientation in orientations),
        placement_height_m=_height(name, values, 'placement_height_m', 0.2),
        pre_placement_height_m=_height(name, values, 'pre_placement_height_m', 0.1),
        size_xy=(float(size[0]), float(size[1])),
        color_rgba=tuple(float(value) for value in color),
        objects=tuple(str(object_id) for object_id in values.get('objects', [])),
    )


def _check_footprint(name: str, size: Any, color: Any) -> None:
    if len(size) != 2 or any(float(value) <= 0.0 for value in size):
        raise ValueError(f'Placement area {name!r} has invalid size_xy')
    if len(color) != 4 or any(not 0.0 <= float(value) <= 1.0 for value in color):
        raise ValueError(f'Placement area {name!r} has invalid color_rgba')


def _height(name: str, values: Mapping[str, Any], key: str, default: float) -> float:
    height = float(values.get(key, default))
    if not isfinite(height) or height < 0.0:
        raise ValueError(f'Placement area {name!r} has invalid {key}')
    return height


def _pose(name: str, position: Any, orientation: Any) -> Pose:
    """Return a surface pose with a normalized orientation."""
    if len(position) != 3 or len(orientation) != 4:
        raise ValueError(f'Placement area {name!r} pose arrays must have lengths 3 and 4')
    norm = sqrt(sum(float(value) ** 2 for value in orientation))
    if norm <= 1e-12:
        raise ValueError(f'Placement area {name!r} orientation must have non-zero length')
    return Pose(
        position=tuple(float(value) for value in position),
        orientation_xyzw=tuple(float(value) / norm for value in orientation),
    )
