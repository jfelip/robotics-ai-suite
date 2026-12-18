# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Object catalog discovery, cross-validation and queries."""

from collections.abc import Iterable
from dataclasses import dataclass
from pathlib import Path

from object_manipulation_primitives.catalog.loader import load_end_effector_profile, load_object
from object_manipulation_primitives.catalog.models import (
    EndEffectorProfile,
    GraspDefinition,
    ObjectDefinition,
)


def package_config_root() -> Path:
    """Return the ``config`` directory installed with this package."""
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory('object_manipulation_primitives')) / 'config'


@dataclass(frozen=True)
class Catalog:
    """Validated collection of known objects and end-effector profiles."""

    objects: dict[str, ObjectDefinition]
    end_effectors: dict[str, EndEffectorProfile]

    @classmethod
    def load(cls, config_root: Path | None = None) -> 'Catalog':
        """Load and cross-validate ``objects/`` and ``end_effectors/`` of a config tree.

        Args:
            config_root: Directory holding the two subdirectories. The installed
                package configuration is used when it is ``None``.

        Returns:
            The validated catalog.
        """
        config_root = config_root or package_config_root()
        object_paths = sorted((config_root / 'objects').glob('*.yaml'))
        profile_paths = sorted((config_root / 'end_effectors').glob('*.yaml'))
        if not object_paths:
            raise ValueError(f'No object YAML files found in {config_root / "objects"}')
        if not profile_paths:
            raise ValueError(
                f'No end-effector YAML files found in {config_root / "end_effectors"}')
        catalog = cls(
            objects=_unique_by_id((load_object(path) for path in object_paths), 'object_id'),
            end_effectors=_unique_by_id(
                (load_end_effector_profile(path) for path in profile_paths), 'profile_id'),
        )
        catalog._validate_references()
        return catalog

    def _validate_references(self) -> None:
        for definition in self.objects.values():
            for grasp in definition.grasps:
                name = f'{definition.object_id}/{grasp.grasp_id}'
                profile = self.end_effectors.get(grasp.end_effector_profile)
                if profile is None:
                    raise ValueError(
                        f'{name}: unknown end-effector profile {grasp.end_effector_profile}')
                if not profile.min_width_m <= grasp.gripper_width_m <= profile.max_width_m:
                    raise ValueError(
                        f'{name}: gripper_width_m {grasp.gripper_width_m} is outside '
                        f'profile range [{profile.min_width_m}, {profile.max_width_m}]')

    def get_object(self, object_id: str) -> ObjectDefinition:
        """Return an object by ID or alias."""
        if object_id in self.objects:
            return self.objects[object_id]
        for definition in self.objects.values():
            if object_id in definition.aliases:
                return definition
        raise KeyError(
            f'Unknown object {object_id!r}; available: {", ".join(sorted(self.objects))}')

    def grasps(
        self,
        object_id: str,
        *,
        skill: str | None = None,
        profile: str | None = None,
    ) -> tuple[GraspDefinition, ...]:
        """Return deterministically ordered grasps matching optional filters."""
        candidates = [
            grasp for grasp in self.get_object(object_id).grasps
            if (not skill or skill in grasp.skills)
            and (not profile or grasp.end_effector_profile == profile)
        ]
        return tuple(sorted(
            candidates,
            key=lambda grasp: (
                grasp.priority,
                -(grasp.quality if grasp.quality is not None else -1.0),
                grasp.grasp_id,
            ),
        ))


def _unique_by_id(items: Iterable, attribute: str) -> dict:
    result = {}
    for item in items:
        item_id = getattr(item, attribute)
        if item_id in result:
            raise ValueError(f'Duplicate {attribute}: {item_id}')
        result[item_id] = item
    return result
