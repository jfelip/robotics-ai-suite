# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Tick-driven place primitive."""

import time
from collections.abc import Callable

from object_manipulation_primitives.catalog.catalog import Catalog
from object_manipulation_primitives.catalog.models import GraspDefinition, Pose, Quaternion
from object_manipulation_primitives.execution.interfaces import (
    ArmMotionController,
    GripperController,
    HeldObjectContext,
    MotionTolerances,
    PrimitiveResult,
    PrimitiveState,
)
from object_manipulation_primitives.execution.primitive import ARM_STATES, Primitive
from object_manipulation_primitives.geometry.transforms import translated


class PlacePrimitive(Primitive):
    """Place a held catalog object at a caller-supplied object pose.

    The sequence is: transport to a via point above the target, move to the
    preplace pose, approach slowly (stopping early on contact force), open the
    gripper and wait, then retreat to the preplace pose.
    """

    name = 'place'

    def __init__(
        self,
        catalog: Catalog,
        arm: ArmMotionController,
        gripper: GripperController,
        *,
        clock: Callable[[], float] = time.monotonic,
        force_provider: Callable[[], float] | None = None,
        force_threshold_n: float = 0.0,
        approach_speed_scale: float = 0.2,
        motion_tolerances: MotionTolerances | None = None,
        release_dwell_time_sec: float = 0.5,
        transport_orientation_xyzw: Quaternion | None = None,
        transport_motion_tolerances: MotionTolerances | None = None,
    ) -> None:
        """Store the catalog, the controller ports and the motion settings.

        Args:
            catalog: Objects and their grasps.
            arm: Cartesian arm controller.
            gripper: Gripper controller.
            clock: Time source in seconds.
            force_provider: Returns the contact force magnitude in newtons.
            force_threshold_n: Contact force that stops the approach; 0 disables it.
            approach_speed_scale: Speed scale of the final approach, in (0, 1].
            motion_tolerances: Tolerances of the preplace, approach and retreat.
            release_dwell_time_sec: Wait after opening, before the retreat.
            transport_orientation_xyzw: Orientation of the transport via point;
                the target orientation when ``None``.
            transport_motion_tolerances: Tolerances of the transport via point.
        """
        super().__init__(catalog, arm, gripper, clock)
        if release_dwell_time_sec < 0.0:
            raise ValueError('release dwell time must be non-negative')
        self._force_provider = force_provider
        self._force_threshold_n = float(force_threshold_n)
        self._approach_speed_scale = float(approach_speed_scale)
        self._motion_tolerances = motion_tolerances
        self._release_dwell_time_sec = float(release_dwell_time_sec)
        self._transport_orientation_xyzw = transport_orientation_xyzw
        self._transport_motion_tolerances = transport_motion_tolerances
        self._target_object_pose = Pose()
        self._preplace_pose = Pose()
        self._transport_pending = False
        self._release_dwell_deadline = 0.0
        self._ticks = {
            PrimitiveState.MOVING_TO_PREGRASP: self._tick_preplace,
            PrimitiveState.APPROACHING: self._tick_place,
            PrimitiveState.ACTUATING: self._tick_open,
            PrimitiveState.RETREATING: self._tick_retreat,
        }

    def start(
        self,
        held_object: HeldObjectContext,
        target_object_pose: Pose,
        frame_id: str,
        *,
        timeout_sec: float = 10.0,
        pre_placement_height_m: float | None = None,
    ) -> PrimitiveResult:
        """Validate the held object and start the transport to the preplace pose.

        Args:
            held_object: Object and grasp returned by the pick.
            target_object_pose: Object pose to place at, in ``frame_id``.
            frame_id: Frame of the target and of every arm target.
            timeout_sec: Timeout of each arm and gripper command.
            pre_placement_height_m: Preplace height above the target; the grasp's
                pregrasp distance along its approach when ``None``.

        Returns:
            The result after the start request.
        """
        rejected = self._rejected_start()
        if rejected is not None:
            return rejected
        if timeout_sec <= 0.0:
            return self._fail('invalid_timeout', 'timeout_sec must be positive')
        if pre_placement_height_m is not None and pre_placement_height_m < 0.0:
            return self._fail(
                'invalid_preplacement_height', 'pre_placement_height_m must be non-negative')
        self._grasp = self._held_grasp(held_object)
        if self._grasp is None:
            return self._fail('unknown_grasp', 'Held grasp is not in the catalog')
        if 'place' not in self._grasp.skills:
            return self._fail('unsupported_skill', 'Held grasp does not support place')
        self._target_object_pose = target_object_pose
        self._frame_id = frame_id
        self._timeout_sec = timeout_sec
        self._release_dwell_deadline = 0.0
        self._preplace_pose = self._preplace(target_object_pose, pre_placement_height_m)
        self._transport_pending = True
        return self._move(
            self._transport_via_point(), self._transport_motion_tolerances or
            self._motion_tolerances, PrimitiveState.MOVING_TO_PREGRASP, 'Moving to preplace',
            'preplace_rejected')

    def tick(self) -> PrimitiveResult:
        """Advance at most one controller transition."""
        tick = self._ticks.get(self.state)
        return tick() if tick is not None else self.result

    def cancel(self) -> PrimitiveResult:
        """Cancel whichever arm or gripper command is active."""
        if self.state in ARM_STATES:
            self._arm.cancel_pose_motion()
        elif self.state == PrimitiveState.ACTUATING:
            self._gripper.cancel_gripper_command()
            self._release_dwell_deadline = 0.0
        return self._mark_cancelled()

    def _held_grasp(self, held_object: HeldObjectContext) -> GraspDefinition | None:
        definition = self._catalog.get_object(held_object.object_id)
        return next(
            (grasp for grasp in definition.grasps
             if grasp.grasp_id == held_object.grasp_id
             and grasp.end_effector_profile == held_object.end_effector_profile),
            None,
        )

    def _preplace(self, target: Pose, height_m: float | None) -> Pose:
        assert self._grasp is not None
        preplace = translated(
            target, tuple(-value for value in self._grasp.approach_vector),
            self._grasp.pregrasp_distance_m)
        if height_m is None:
            return preplace
        return Pose(
            position=(preplace.position[0], preplace.position[1], target.position[2] + height_m),
            orientation_xyzw=preplace.orientation_xyzw,
        )

    def _transport_via_point(self) -> Pose:
        """Return the XY midpoint of preplace and target at the preplace height."""
        preplace, target = self._preplace_pose, self._target_object_pose
        return Pose(
            position=(
                (preplace.position[0] + target.position[0]) / 2.0,
                (preplace.position[1] + target.position[1]) / 2.0,
                preplace.position[2],
            ),
            orientation_xyzw=self._transport_orientation_xyzw or target.orientation_xyzw,
        )

    def _tick_preplace(self) -> PrimitiveResult:
        pending = self._outcome(
            self._arm.tick_pose_motion(stop_on_reach=False), 'preplace_failed', 'Preplace failed')
        if pending is not None:
            return pending
        if self._transport_pending:
            self._transport_pending = False
            return self._move(
                self._preplace_pose, self._motion_tolerances, PrimitiveState.MOVING_TO_PREGRASP,
                'Moving to preplace', 'preplace_rejected')
        if not self._arm.transition_pose_motion(
            self._target_object_pose, self._frame_id, self._timeout_sec,
            speed_scale=self._approach_speed_scale,
        ):
            return self._fail('place_rejected', 'Place motion was rejected')
        return self._running(PrimitiveState.APPROACHING, 'Approaching place pose')

    def _contact(self) -> bool:
        return (
            self._force_provider is not None
            and self._force_threshold_n > 0.0
            and self._force_provider() >= self._force_threshold_n
        )

    def _tick_place(self) -> PrimitiveResult:
        if self._contact():
            self._arm.cancel_pose_motion()
        else:
            pending = self._outcome(
                self._arm.tick_pose_motion(), 'place_failed', 'Place motion failed')
            if pending is not None:
                return pending
        return self._command_gripper(
            self._opening_width(), PrimitiveState.ACTUATING, 'Releasing object',
            'release_rejected')

    def _tick_open(self) -> PrimitiveResult:
        if self._release_dwell_deadline <= 0.0:
            pending = self._outcome(
                self._gripper.tick_gripper_command(), 'release_failed', 'Release failed')
            if pending is not None:
                return pending
            self._release_dwell_deadline = self._now() + self._release_dwell_time_sec
            return self._running(PrimitiveState.ACTUATING, 'Gripper released; waiting before lift')
        if self._now() < self._release_dwell_deadline:
            return self._running(
                PrimitiveState.ACTUATING, 'Waiting for object to separate before lift')
        self._release_dwell_deadline = 0.0
        return self._move(
            self._preplace_pose, self._motion_tolerances, PrimitiveState.RETREATING,
            'Retreating after release', 'retreat_rejected')

    def _tick_retreat(self) -> PrimitiveResult:
        pending = self._outcome(self._arm.tick_pose_motion(), 'retreat_failed', 'Retreat failed')
        return pending or self._set(PrimitiveState.SUCCEEDED, 'ok', 'Object placed')
