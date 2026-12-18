# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Typed object, grasp and end-effector catalog models."""

from dataclasses import dataclass
from math import isclose, isfinite, sqrt

Vector3 = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]


def _require_finite(name: str, values: tuple[float, ...]) -> None:
    if not all(isfinite(value) for value in values):
        raise ValueError(f'{name} must contain only finite values')


def _require_identifier(name: str, value: str) -> None:
    if not value or not value.strip():
        raise ValueError(f'{name} must not be empty')
    if value != value.strip():
        raise ValueError(f'{name} must not have surrounding whitespace')


def _require_unit(name: str, vector: tuple[float, ...]) -> None:
    _require_finite(name, vector)
    norm = sqrt(sum(value * value for value in vector))
    if not isclose(norm, 1.0, rel_tol=0.0, abs_tol=1e-6):
        raise ValueError(f'{name} must be normalized; observed norm {norm:.9f}')


def _require_unique(name: str, values: tuple[str, ...]) -> None:
    if len(values) != len(set(values)):
        raise ValueError(f'{name} must be unique')


@dataclass(frozen=True)
class Pose:
    """Rigid pose with an ``xyzw`` quaternion."""

    position: Vector3 = (0.0, 0.0, 0.0)
    orientation_xyzw: Quaternion = (0.0, 0.0, 0.0, 1.0)

    def __post_init__(self) -> None:
        """Validate finite values and a unit quaternion."""
        _require_finite('position', self.position)
        _require_unit('orientation_xyzw', self.orientation_xyzw)


@dataclass(frozen=True)
class OrientedBoundingBox:
    """Object-relative oriented bounding box."""

    center: Pose
    size_m: Vector3

    def __post_init__(self) -> None:
        """Validate positive SI dimensions."""
        _require_finite('size_m', self.size_m)
        if any(value <= 0.0 for value in self.size_m):
            raise ValueError('size_m values must be positive')


@dataclass(frozen=True)
class GraspDefinition:
    """Object-relative grasp configuration and supported skill labels."""

    grasp_id: str
    pose: Pose
    end_effector_profile: str
    gripper_width_m: float
    skills: tuple[str, ...]
    gripper_open_width_m: float | None = None
    gripper_closed_width_m: float | None = None
    priority: int = 0
    quality: float | None = None
    approach_vector: Vector3 = (0.0, 0.0, -1.0)
    retreat_vector: Vector3 | None = None
    pregrasp_distance_m: float = 0.10
    retreat_distance_m: float = 0.10
    clearance_m: float = 0.01

    def __post_init__(self) -> None:
        """Validate labels, dimensions and approach direction."""
        self._validate_labels()
        self._validate_dimensions()
        _require_unit('approach_vector', self.approach_vector)
        if self.retreat_vector is not None:
            _require_unit('retreat_vector', self.retreat_vector)
        if self.quality is not None and not isfinite(self.quality):
            raise ValueError('quality must be finite')

    @property
    def open_width_m(self) -> float:
        """Return the pre-grasp opening: explicit, or the grasp width plus clearance."""
        if self.gripper_open_width_m is not None:
            return self.gripper_open_width_m
        return self.gripper_width_m + self.clearance_m

    @property
    def closed_width_m(self) -> float:
        """Return the commanded closing width: explicit, or the grasp width."""
        if self.gripper_closed_width_m is not None:
            return self.gripper_closed_width_m
        return self.gripper_width_m

    def _validate_labels(self) -> None:
        _require_identifier('grasp_id', self.grasp_id)
        _require_identifier('end_effector_profile', self.end_effector_profile)
        if not self.skills:
            raise ValueError('skills must contain at least one label')
        for skill in self.skills:
            _require_identifier('skill', skill)
        _require_unique('skills', self.skills)

    def _validate_dimensions(self) -> None:
        distances = {
            'gripper_width_m': self.gripper_width_m,
            'gripper_open_width_m': self.gripper_open_width_m,
            'gripper_closed_width_m': self.gripper_closed_width_m,
            'pregrasp_distance_m': self.pregrasp_distance_m,
            'retreat_distance_m': self.retreat_distance_m,
            'clearance_m': self.clearance_m,
        }
        for name, value in distances.items():
            if value is not None and (not isfinite(value) or value < 0.0):
                raise ValueError(f'{name} must be finite and non-negative')
        if self.open_width_m < self.closed_width_m:
            raise ValueError('gripper_open_width_m must be >= gripper_closed_width_m')


@dataclass(frozen=True)
class ObjectDefinition:
    """Known object geometry and its configured grasps."""

    schema_version: int
    object_id: str
    bounding_box: OrientedBoundingBox
    grasps: tuple[GraspDefinition, ...]
    aliases: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        """Validate schema version and unique object-local identifiers."""
        if self.schema_version != 1:
            raise ValueError(f'Unsupported schema_version {self.schema_version}; expected 1')
        _require_identifier('object_id', self.object_id)
        _require_unique('grasp_id values', tuple(grasp.grasp_id for grasp in self.grasps))
        for alias in self.aliases:
            _require_identifier('alias', alias)
        _require_unique('aliases', self.aliases)


@dataclass(frozen=True)
class EndEffectorProfile:
    """Gripper width and effort limits used to validate and command grasps."""

    schema_version: int
    profile_id: str
    min_width_m: float
    max_width_m: float
    default_max_effort_n: float
    base_mesh: str | None = None
    finger_mesh: str | None = None

    def __post_init__(self) -> None:
        """Validate the profile identifier and physical limits."""
        if self.schema_version != 1:
            raise ValueError(f'Unsupported schema_version {self.schema_version}; expected 1')
        _require_identifier('profile_id', self.profile_id)
        if self.base_mesh is not None:
            _require_identifier('base_mesh', self.base_mesh)
        if self.finger_mesh is not None:
            _require_identifier('finger_mesh', self.finger_mesh)
        _require_finite(
            'end-effector limits',
            (self.min_width_m, self.max_width_m, self.default_max_effort_n),
        )
        if self.min_width_m < 0.0:
            raise ValueError('min_width_m must be non-negative')
        if self.max_width_m <= self.min_width_m:
            raise ValueError('max_width_m must exceed min_width_m')
        if self.default_max_effort_n <= 0.0:
            raise ValueError('default_max_effort_n must be positive')
