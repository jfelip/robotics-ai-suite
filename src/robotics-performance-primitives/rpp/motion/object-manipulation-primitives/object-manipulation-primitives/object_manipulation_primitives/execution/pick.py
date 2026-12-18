# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Tick-driven pick primitive."""

import time
from collections.abc import Callable

from object_manipulation_primitives.catalog.catalog import Catalog
from object_manipulation_primitives.catalog.models import GraspDefinition, Pose
from object_manipulation_primitives.execution.interfaces import (
    ArmMotionController,
    GripperController,
    HeldObjectContext,
    MotionTolerances,
    PrimitiveResult,
    PrimitiveState,
)
from object_manipulation_primitives.execution.primitive import ARM_STATES, Primitive
from object_manipulation_primitives.geometry.transforms import compose, pregrasp_pose

# Extra settle time per metre of closing travel; wide openings need longer to close.
SETTLE_TIME_PER_WIDTH_S_PER_M = 50.0


class PickPrimitive(Primitive):
    """Pick a known object with its configured, skill-compatible grasps.

    The sequence is: open the gripper, move to the pregrasp of the first grasp the
    arm accepts, approach, close and hold, then lift.
    """

    name = 'pick'

    def __init__(
        self,
        catalog: Catalog,
        arm: ArmMotionController,
        gripper: GripperController,
        *,
        clock: Callable[[], float] = time.monotonic,
        motion_tolerances: MotionTolerances | None = None,
        retreat_motion_tolerances: MotionTolerances | None = None,
        lift_distance_m: float | None = None,
        grasp_settle_time_sec: float = 1.0,
        max_grasp_settle_time_sec: float = 3.0,
    ) -> None:
        """Store the catalog, the controller ports and the motion settings.

        Args:
            catalog: Objects and their grasps.
            arm: Cartesian arm controller.
            gripper: Gripper controller.
            clock: Time source in seconds.
            motion_tolerances: Tolerances of the pregrasp and approach motions.
            retreat_motion_tolerances: Tolerances of the lift.
            lift_distance_m: Lift distance; the grasp's retreat distance when ``None``.
            grasp_settle_time_sec: Minimum hold time after closing, before the lift.
            max_grasp_settle_time_sec: Maximum hold time after closing.
        """
        super().__init__(catalog, arm, gripper, clock)
        if grasp_settle_time_sec < 0.0:
            raise ValueError('grasp settle time must be non-negative')
        if max_grasp_settle_time_sec < grasp_settle_time_sec:
            raise ValueError('max grasp settle time must be >= grasp settle time')
        self._motion_tolerances = motion_tolerances
        self._retreat_motion_tolerances = retreat_motion_tolerances
        self._lift_distance_m = lift_distance_m
        self._grasp_settle_time_sec = float(grasp_settle_time_sec)
        self._max_grasp_settle_time_sec = float(max_grasp_settle_time_sec)
        self._candidates: tuple[GraspDefinition, ...] = ()
        self._candidate_index = 0
        self._object_id = ''
        self._object_pose = Pose()
        self._close_settle_deadline = 0.0
        self._close_limit_deadline = 0.0
        self._close_settle_duration = 0.0
        self._close_command_complete = False
        self._ticks = {
            PrimitiveState.PREPARING: self._tick_prepare,
            PrimitiveState.MOVING_TO_PREGRASP: self._tick_pregrasp,
            PrimitiveState.APPROACHING: self._tick_approach,
            PrimitiveState.ACTUATING: self._tick_close,
            PrimitiveState.RETREATING: self._tick_retreat,
        }

    def start(
        self,
        object_id: str,
        object_pose: Pose,
        frame_id: str,
        *,
        end_effector_profile: str,
        timeout_sec: float = 10.0,
        preferred_grasp_id: str | None = None,
    ) -> PrimitiveResult:
        """Validate a request and start opening the gripper for the first candidate.

        Args:
            object_id: Catalog object ID or alias.
            object_pose: Object pose in ``frame_id``.
            frame_id: Frame of the object pose and of every arm target.
            end_effector_profile: Profile the grasps must use.
            timeout_sec: Timeout of each arm and gripper command.
            preferred_grasp_id: Grasp tried first; the catalog order follows.

        Returns:
            The result after the start request.
        """
        rejected = self._rejected_start()
        if rejected is not None:
            return rejected
        candidates = self._catalog.grasps(object_id, skill='pick', profile=end_effector_profile)
        if not candidates:
            return self._fail(
                'no_compatible_grasp', f'No pick grasp for {object_id}/{end_effector_profile}')
        if timeout_sec <= 0.0:
            return self._fail('invalid_timeout', 'timeout_sec must be positive')
        self._candidates = tuple(
            sorted(candidates, key=lambda grasp: grasp.grasp_id != preferred_grasp_id))
        self._candidate_index = 0
        self._grasp = self._candidates[0]
        self._object_id = self._catalog.get_object(object_id).object_id
        self._object_pose = object_pose
        self._frame_id = frame_id
        self._timeout_sec = timeout_sec
        self._close_settle_deadline = 0.0
        self._close_limit_deadline = 0.0
        self._close_command_complete = False
        if self._motion_tolerances is not None:
            self._arm.set_motion_tolerances(self._motion_tolerances)
        return self._command_gripper(
            self._opening_width(), PrimitiveState.PREPARING, 'Opening gripper',
            'gripper_rejected')

    def tick(self) -> PrimitiveResult:
        """Advance at most one controller transition."""
        tick = self._ticks.get(self.state)
        return tick() if tick is not None else self.result

    def cancel(self) -> PrimitiveResult:
        """Cancel whichever arm or gripper command is active."""
        if self.state in ARM_STATES:
            self._arm.cancel_pose_motion()
            self._gripper.cancel_gripper_command()
        elif self.state in (PrimitiveState.PREPARING, PrimitiveState.ACTUATING):
            self._gripper.cancel_gripper_command()
            self._close_settle_deadline = 0.0
            self._close_limit_deadline = 0.0
            self._close_command_complete = False
        return self._mark_cancelled()

    def _tick_prepare(self) -> PrimitiveResult:
        pending = self._outcome(
            self._gripper.tick_gripper_command(), 'gripper_failed', 'Pre-open failed')
        return pending or self._begin_pregrasp()

    def _begin_pregrasp(self) -> PrimitiveResult:
        """Move to the pregrasp of the first candidate whose motion is accepted."""
        while self._candidate_index < len(self._candidates):
            self._grasp = self._candidates[self._candidate_index]
            self._gripper.publish_gripper_hold()
            local_target = pregrasp_pose(
                self._grasp.pose, self._grasp.approach_vector, self._grasp.pregrasp_distance_m)
            target = compose(self._object_pose, local_target)
            if self._arm.start_pose_motion(target, self._frame_id, self._timeout_sec):
                return self._running(
                    PrimitiveState.MOVING_TO_PREGRASP,
                    f'Moving to {self._grasp.grasp_id} pregrasp')
            self._candidate_index += 1
        return self._fail('all_grasps_rejected', 'No candidate pregrasp motion was accepted')

    def _tick_pregrasp(self) -> PrimitiveResult:
        pending = self._outcome(
            self._arm.tick_pose_motion(stop_on_reach=False),
            'pregrasp_motion_failed', 'Pregrasp motion failed')
        if pending is not None:
            return pending
        assert self._grasp is not None
        self._gripper.publish_gripper_hold()
        return self._move(
            compose(self._object_pose, self._grasp.pose), self._motion_tolerances,
            PrimitiveState.APPROACHING, 'Approaching grasp', 'approach_rejected')

    def _tick_approach(self) -> PrimitiveResult:
        pending = self._outcome(
            self._arm.tick_pose_motion(), 'approach_failed', 'Approach motion failed')
        if pending is not None:
            return pending
        assert self._grasp is not None
        closing_travel = max(0.0, self._grasp.open_width_m - self._grasp.closed_width_m)
        self._close_settle_duration = min(
            self._max_grasp_settle_time_sec,
            max(self._grasp_settle_time_sec, closing_travel * SETTLE_TIME_PER_WIDTH_S_PER_M),
        )
        return self._command_gripper(
            self._grasp.closed_width_m, PrimitiveState.ACTUATING, 'Closing gripper',
            'gripper_rejected')

    def _tick_close(self) -> PrimitiveResult:
        if not self._close_command_complete:
            pending = self._outcome(
                self._gripper.tick_gripper_command(), 'grasp_failed', 'Grasp failed')
            if pending is not None:
                return pending
            self._close_command_complete = True
            self._close_settle_deadline = self._now() + self._close_settle_duration
            self._close_limit_deadline = self._now() + self._max_grasp_settle_time_sec
            return self._running(
                PrimitiveState.ACTUATING,
                f'Gripper closed; holding for {self._close_settle_duration:.2f}s before lift')
        if self._now() < self._close_settle_deadline:
            return self._running(PrimitiveState.ACTUATING, 'Holding closed gripper before lift')
        if not self._gripper.gripper_settled() and self._now() < self._close_limit_deadline:
            return self._running(PrimitiveState.ACTUATING, 'Waiting for the gripper to close')
        self._close_settle_deadline = 0.0
        self._close_limit_deadline = 0.0
        return self._move(
            self._lift_target(), self._retreat_motion_tolerances, PrimitiveState.RETREATING,
            'Retreating with object', 'retreat_rejected')

    def _lift_target(self) -> Pose:
        assert self._grasp is not None
        distance = (
            self._lift_distance_m if self._lift_distance_m is not None
            else self._grasp.retreat_distance_m)
        direction = self._grasp.retreat_vector or self._grasp.approach_vector
        return compose(self._object_pose, pregrasp_pose(self._grasp.pose, direction, distance))

    def _tick_retreat(self) -> PrimitiveResult:
        pending = self._outcome(self._arm.tick_pose_motion(), 'retreat_failed', 'Retreat failed')
        if pending is not None:
            return pending
        assert self._grasp is not None
        held = HeldObjectContext(
            object_id=self._object_id,
            grasp_id=self._grasp.grasp_id,
            end_effector_profile=self._grasp.end_effector_profile,
        )
        return self._set(PrimitiveState.SUCCEEDED, 'ok', 'Object picked', held)
