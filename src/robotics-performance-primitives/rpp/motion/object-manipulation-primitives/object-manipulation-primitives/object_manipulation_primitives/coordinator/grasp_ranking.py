# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Rank the pick grasps of a detected object by reach and by distance to the gripper."""

from dataclasses import dataclass
from math import hypot, sqrt

from object_manipulation_primitives.catalog.catalog import Catalog
from object_manipulation_primitives.catalog.models import GraspDefinition, Pose
from object_manipulation_primitives.geometry.transforms import compose, pose_distance


@dataclass(frozen=True)
class GraspRanking:
    """Reach limit and distance weights of the grasp ranking."""

    profile: str
    reach_xy_m: float
    translation_weight: float
    rotation_weight: float

    def rank(
        self,
        catalog: Catalog,
        object_id: str,
        object_pose: Pose,
        gripper_pose: Pose | None,
    ) -> list[GraspDefinition]:
        """Return the reachable pick grasps, closest to the gripper first.

        A grasp is reachable when its horizontal distance from the base origin is
        within ``reach_xy_m``. Without a gripper pose the catalog order is kept.
        """
        ranked = []
        for grasp in catalog.grasps(object_id, skill='pick', profile=self.profile):
            grasp_pose = compose(object_pose, grasp.pose)
            if hypot(grasp_pose.position[0], grasp_pose.position[1]) > self.reach_xy_m:
                continue
            ranked.append((self._cost(grasp_pose, gripper_pose), grasp))
        return [grasp for _, grasp in sorted(ranked, key=lambda item: item[0])]

    def _cost(self, grasp_pose: Pose, gripper_pose: Pose | None) -> float:
        if gripper_pose is None:
            return 0.0
        translation = sqrt(sum(
            (grasp - gripper) ** 2
            for grasp, gripper in zip(grasp_pose.position, gripper_pose.position, strict=True)))
        rotation = pose_distance(
            grasp_pose, gripper_pose, translation_weight=0.0, rotation_weight=1.0)
        return self.translation_weight * translation + self.rotation_weight * rotation
