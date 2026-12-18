# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Strict YAML loading for object and end-effector definitions."""

from collections.abc import Mapping
from pathlib import Path
from typing import Any

import yaml

from object_manipulation_primitives.catalog.models import (
    EndEffectorProfile,
    GraspDefinition,
    ObjectDefinition,
    OrientedBoundingBox,
    Pose,
)


class CatalogLoadError(ValueError):
    """Report a malformed catalog file with its source path."""


def _mapping(value: Any, field: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise ValueError(f'{field} must be a mapping')
    return value


def _sequence(value: Any, field: str, length: int | None = None) -> list[Any]:
    if not isinstance(value, list):
        raise ValueError(f'{field} must be a list')
    if length is not None and len(value) != length:
        raise ValueError(f'{field} must contain {length} values')
    return value


def _floats(value: Any, field: str, length: int) -> tuple[float, ...]:
    return tuple(float(item) for item in _sequence(value, field, length))


def _optional_float(data: Mapping[str, Any], key: str) -> float | None:
    return None if data.get(key) is None else float(data[key])


def _pose(data: Any, field: str) -> Pose:
    pose_data = _mapping(data, field)
    return Pose(
        position=_floats(
            pose_data.get('position_m', [0.0, 0.0, 0.0]), f'{field}.position_m', 3),
        orientation_xyzw=_floats(
            pose_data.get('orientation_xyzw', [0.0, 0.0, 0.0, 1.0]),
            f'{field}.orientation_xyzw', 4),
    )


def _grasp(raw: Any, field: str) -> GraspDefinition:
    grasp = _mapping(raw, field)
    retreat = grasp.get('retreat_vector')
    return GraspDefinition(
        grasp_id=str(grasp['grasp_id']),
        pose=_pose(grasp['pose'], f'{field}.pose'),
        end_effector_profile=str(grasp['end_effector_profile']),
        gripper_width_m=float(grasp['gripper_width_m']),
        gripper_open_width_m=_optional_float(grasp, 'gripper_open_width_m'),
        gripper_closed_width_m=_optional_float(grasp, 'gripper_closed_width_m'),
        skills=tuple(str(skill) for skill in _sequence(grasp['skills'], f'{field}.skills')),
        priority=int(grasp.get('priority', 0)),
        quality=_optional_float(grasp, 'quality'),
        approach_vector=_floats(
            grasp.get('approach_vector', [0.0, 0.0, -1.0]), f'{field}.approach_vector', 3),
        retreat_vector=None if retreat is None else _floats(
            retreat, f'{field}.retreat_vector', 3),
        pregrasp_distance_m=float(grasp.get('pregrasp_distance_m', 0.10)),
        retreat_distance_m=float(grasp.get('retreat_distance_m', 0.10)),
        clearance_m=float(grasp.get('clearance_m', 0.01)),
    )


def _read_root(path: Path) -> Mapping[str, Any]:
    return _mapping(yaml.safe_load(path.read_text(encoding='utf-8')), 'root')


def load_object(path: Path) -> ObjectDefinition:
    """Load one object definition from YAML."""
    try:
        data = _read_root(path)
        box_data = _mapping(data['bounding_box'], 'bounding_box')
        raw_grasps = _sequence(data.get('grasps', []), 'grasps')
        return ObjectDefinition(
            schema_version=int(data['schema_version']),
            object_id=str(data['object_id']),
            aliases=tuple(str(alias) for alias in _sequence(data.get('aliases', []), 'aliases')),
            bounding_box=OrientedBoundingBox(
                center=_pose(box_data.get('center', {}), 'bounding_box.center'),
                size_m=_floats(box_data['size_m'], 'bounding_box.size_m', 3),
            ),
            grasps=tuple(
                _grasp(raw, f'grasps[{index}]') for index, raw in enumerate(raw_grasps)),
        )
    except (KeyError, TypeError, ValueError, yaml.YAMLError) as error:
        raise CatalogLoadError(f'{path}: {error}') from error


def load_end_effector_profile(path: Path) -> EndEffectorProfile:
    """Load one end-effector profile from YAML."""
    try:
        data = _read_root(path)
        return EndEffectorProfile(
            schema_version=int(data['schema_version']),
            profile_id=str(data['profile_id']),
            min_width_m=float(data['min_width_m']),
            max_width_m=float(data['max_width_m']),
            default_max_effort_n=float(data['default_max_effort_n']),
            base_mesh=None if data.get('base_mesh') is None else str(data['base_mesh']),
            finger_mesh=None if data.get('finger_mesh') is None else str(data['finger_mesh']),
        )
    except (KeyError, TypeError, ValueError, yaml.YAMLError) as error:
        raise CatalogLoadError(f'{path}: {error}') from error
