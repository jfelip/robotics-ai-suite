# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Generic tabletop sorting and pick-and-place TaskInterface plugins."""

import math
from typing import Any, Dict, List, Optional, Tuple

from rpp_env_core.task_interface import (
    ResetWorldAction,
    TaskAction,
    TaskEvaluation,
    TaskInterface,
)

DEFAULT_TIME_LIMIT_S = 120.0
DEFAULT_BUCKET_BODY = 'bucket_blue'
DEFAULT_TARGET_OBJECTS = ('apple_1', 'apple_2')
DEFAULT_BUCKET_AREA_XY_M = (0.28, 0.28)
DEFAULT_BUCKET_MAX_Z_OFFSET_M = 0.15
DEFAULT_BUCKET_MIN_Z_OFFSET_M = -0.06

DEFAULT_CUBE_BODY = 'red_cube'
DEFAULT_BOWL_BODY = 'teal_bowl'
DEFAULT_BOWL_XY_RADIUS_M = 0.085
DEFAULT_BOWL_Z_MIN_OFFSET_M = -0.02
DEFAULT_BOWL_Z_MAX_OFFSET_M = 0.10
DEFAULT_APPROACH_SCALE_M = 0.50


def _body_pos(sim_state: Dict[str, Any], body_name: str) -> Optional[Tuple[float, float, float]]:
    """Return world XYZ position of a body's primary link from sim_state."""
    body = (sim_state.get('bodies') or {}).get(body_name)
    if not body:
        return None
    links = body.get('links') or {}
    if not links:
        return None
    link = next(iter(links.values()))
    pos = link.get('pos')
    if pos is None or len(pos) < 3:
        return None
    return (float(pos[0]), float(pos[1]), float(pos[2]))


def _inside_bucket(
    obj_pos: Tuple[float, float, float],
    bucket_pos: Tuple[float, float, float],
    half_x_m: float,
    half_y_m: float,
    z_min_offset_m: float,
    z_max_offset_m: float,
) -> bool:
    """Return True when obj_pos lies inside the bucket footprint and Z band."""
    dx = abs(obj_pos[0] - bucket_pos[0])
    dy = abs(obj_pos[1] - bucket_pos[1])
    dz = obj_pos[2] - bucket_pos[2]
    return (
        dx <= half_x_m
        and dy <= half_y_m
        and z_min_offset_m <= dz <= z_max_offset_m
    )


class BucketSortTask(TaskInterface):
    """Score placing target tabletop objects inside a target placement bucket."""

    def __init__(self, params: Optional[Dict[str, Any]] = None) -> None:
        """Initialize sorting parameters."""
        super().__init__(params)
        raw_targets = self.params.get('target_objects', list(DEFAULT_TARGET_OBJECTS))
        self._target_objects: List[str] = [str(name) for name in raw_targets]
        self._target_bucket: str = str(self.params.get('target_bucket', DEFAULT_BUCKET_BODY))
        area_xy = self.params.get('area_size_xy', list(DEFAULT_BUCKET_AREA_XY_M))
        self._half_x_m: float = float(area_xy[0]) * 0.5
        self._half_y_m: float = float(area_xy[1]) * 0.5
        self._z_min_offset_m: float = float(
            self.params.get('min_z_offset_m', DEFAULT_BUCKET_MIN_Z_OFFSET_M)
        )
        self._z_max_offset_m: float = float(
            self.params.get('max_z_offset_m', DEFAULT_BUCKET_MAX_Z_OFFSET_M)
        )
        self._time_limit_s: float = float(self.params.get('time_limit_s', DEFAULT_TIME_LIMIT_S))
        require_all = bool(self.params.get('require_all', False))
        default_required = len(self._target_objects) if require_all else 1
        self._min_placed: int = max(
            1, int(self.params.get('min_objects_placed', default_required))
        )

    def reset(
        self,
        seed: Optional[int] = None,
        robot_name: str = '',
    ) -> List[TaskAction]:
        """Reset simulation world to initial tabletop props layout."""
        del seed, robot_name
        self._last_eval = None
        return [ResetWorldAction()]

    def evaluate(
        self,
        sim_state: Dict[str, Any],
        wrenches: Dict[str, Any],
        elapsed_s: float,
    ) -> TaskEvaluation:
        """Evaluate how many target objects rest inside the target bucket."""
        del wrenches
        bucket_pos = _body_pos(sim_state, self._target_bucket)
        if bucket_pos is None:
            timed_out = elapsed_s >= self._time_limit_s
            result = TaskEvaluation(
                status='timeout' if timed_out else 'running',
                score=0.0,
                done=timed_out,
                success=False,
                elapsed_s=elapsed_s,
                breakdown={'placed_count': 0, 'required_count': self._min_placed},
                reason=f"Target bucket '{self._target_bucket}' not present.",
            )
            self._last_eval = result
            return result

        placed: List[str] = []
        min_dist_m: Optional[float] = None
        for obj_name in self._target_objects:
            pos = _body_pos(sim_state, obj_name)
            if pos is None:
                continue
            dist_m = math.hypot(pos[0] - bucket_pos[0], pos[1] - bucket_pos[1])
            min_dist_m = dist_m if min_dist_m is None else min(min_dist_m, dist_m)
            if _inside_bucket(
                pos,
                bucket_pos,
                self._half_x_m,
                self._half_y_m,
                self._z_min_offset_m,
                self._z_max_offset_m,
            ):
                placed.append(obj_name)

        placed_count = len(placed)
        success = placed_count >= self._min_placed
        timed_out = elapsed_s >= self._time_limit_s
        done = success or timed_out
        status = 'success' if success else ('timeout' if timed_out else 'running')
        score = min(1.0, float(placed_count) / float(self._min_placed))
        breakdown: Dict[str, Any] = {
            'placed_objects': placed,
            'placed_count': placed_count,
            'required_count': self._min_placed,
            'target_bucket': self._target_bucket,
        }
        if min_dist_m is not None:
            breakdown['closest_target_xy_m'] = round(min_dist_m, 4)

        result = TaskEvaluation(
            status=status,
            score=score,
            done=done,
            success=success,
            elapsed_s=elapsed_s,
            breakdown=breakdown,
            reason=f"{placed_count}/{self._min_placed} target objects in '{self._target_bucket}'.",
        )
        self._last_eval = result
        return result


class CubeInBowlTask(TaskInterface):
    """Score picking a target object (default: red_cube) and placing it in a bowl."""

    def __init__(self, params: Optional[Dict[str, Any]] = None) -> None:
        """Initialize pick-and-place bounds."""
        super().__init__(params)
        self._object_body: str = str(self.params.get('object_body', DEFAULT_CUBE_BODY))
        self._bowl_body: str = str(self.params.get('bowl_body', DEFAULT_BOWL_BODY))
        self._xy_radius_m: float = float(
            self.params.get('xy_radius_m', DEFAULT_BOWL_XY_RADIUS_M)
        )
        self._z_min_offset_m: float = float(
            self.params.get('z_min_offset_m', DEFAULT_BOWL_Z_MIN_OFFSET_M)
        )
        self._z_max_offset_m: float = float(
            self.params.get('z_max_offset_m', DEFAULT_BOWL_Z_MAX_OFFSET_M)
        )
        self._time_limit_s: float = float(self.params.get('time_limit_s', DEFAULT_TIME_LIMIT_S))
        self._instruction: str = str(
            self.params.get('instruction', 'pick up the red cube and place in teal bowl')
        )

    def reset(
        self,
        seed: Optional[int] = None,
        robot_name: str = '',
    ) -> List[TaskAction]:
        """Reset simulation world to initial cube-and-bowl layout."""
        del seed, robot_name
        self._last_eval = None
        return [ResetWorldAction()]

    def evaluate(
        self,
        sim_state: Dict[str, Any],
        wrenches: Dict[str, Any],
        elapsed_s: float,
    ) -> TaskEvaluation:
        """Evaluate object proximity and containment inside the target bowl."""
        del wrenches
        obj_pos = _body_pos(sim_state, self._object_body)
        bowl_pos = _body_pos(sim_state, self._bowl_body)
        if obj_pos is None or bowl_pos is None:
            timed_out = elapsed_s >= self._time_limit_s
            result = TaskEvaluation(
                status='timeout' if timed_out else 'running',
                score=0.0,
                done=timed_out,
                success=False,
                elapsed_s=elapsed_s,
                breakdown={'instruction': self._instruction},
                reason=f"Missing '{self._object_body}' or '{self._bowl_body}'.",
            )
            self._last_eval = result
            return result

        xy_dist_m = math.hypot(obj_pos[0] - bowl_pos[0], obj_pos[1] - bowl_pos[1])
        dz_m = obj_pos[2] - bowl_pos[2]
        inside = (
            xy_dist_m <= self._xy_radius_m
            and self._z_min_offset_m <= dz_m <= self._z_max_offset_m
        )
        timed_out = elapsed_s >= self._time_limit_s
        done = inside or timed_out
        status = 'success' if inside else ('timeout' if timed_out else 'running')
        if inside:
            score = 1.0
        else:
            progress = max(0.0, 1.0 - xy_dist_m / DEFAULT_APPROACH_SCALE_M)
            score = round(0.8 * progress, 4)

        result = TaskEvaluation(
            status=status,
            score=score,
            done=done,
            success=inside,
            elapsed_s=elapsed_s,
            breakdown={
                'xy_distance_m': round(xy_dist_m, 4),
                'z_offset_m': round(dz_m, 4),
                'instruction': self._instruction,
            },
            reason=(
                f"'{self._object_body}' inside '{self._bowl_body}'."
                if inside
                else f"'{self._object_body}' is {xy_dist_m:.3f} m from '{self._bowl_body}'."
            ),
        )
        self._last_eval = result
        return result
