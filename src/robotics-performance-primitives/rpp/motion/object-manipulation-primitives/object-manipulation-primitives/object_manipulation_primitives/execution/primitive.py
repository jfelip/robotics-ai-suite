# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Lifecycle shared by the tick-driven pick and place primitives."""

from collections.abc import Callable

from object_manipulation_primitives.catalog.catalog import Catalog
from object_manipulation_primitives.catalog.models import GraspDefinition, Pose
from object_manipulation_primitives.execution.interfaces import (
    TERMINAL_STATES,
    ArmMotionController,
    ControlResult,
    ControlStatus,
    GripperController,
    HeldObjectContext,
    MotionTolerances,
    PrimitiveResult,
    PrimitiveState,
)

ARM_STATES = frozenset((
    PrimitiveState.MOVING_TO_PREGRASP,
    PrimitiveState.APPROACHING,
    PrimitiveState.RETREATING,
))


class Primitive:
    """State, result and controller helpers of one manipulation primitive."""

    name = 'primitive'

    def __init__(
        self,
        catalog: Catalog,
        arm: ArmMotionController,
        gripper: GripperController,
        clock: Callable[[], float],
    ) -> None:
        """Store the catalog, the controller ports and the time source."""
        self._now = clock
        self._catalog = catalog
        self._arm = arm
        self._gripper = gripper
        self._grasp: GraspDefinition | None = None
        self._frame_id = ''
        self._timeout_sec = 10.0
        self.state = PrimitiveState.IDLE
        self.result = PrimitiveResult(self.state, 'idle', 'Not started')

    @property
    def active(self) -> bool:
        """Whether the primitive is between start and a terminal state."""
        return self.state not in TERMINAL_STATES

    @property
    def grasp_id(self) -> str:
        """Return the grasp the primitive currently uses, or an empty string."""
        return self._grasp.grasp_id if self._grasp is not None else ''

    def reset(self) -> PrimitiveResult:
        """Return a terminal primitive to its idle state."""
        if self.active:
            raise RuntimeError(f'Cannot reset an active {self.name} primitive')
        return self._set(PrimitiveState.IDLE, 'idle', 'Not started')

    def _rejected_start(self) -> PrimitiveResult | None:
        """Report a start request that arrives while the primitive is active."""
        if not self.active:
            return None
        return PrimitiveResult(
            PrimitiveState.FAILED, 'already_running',
            f'{self.name.capitalize()} primitive is already active')

    def _set(
        self,
        state: PrimitiveState,
        code: str,
        message: str,
        held_object: HeldObjectContext | None = None,
    ) -> PrimitiveResult:
        self.state = state
        self.result = PrimitiveResult(state, code, message, held_object)
        return self.result

    def _running(self, state: PrimitiveState, message: str) -> PrimitiveResult:
        return self._set(state, 'running', message)

    def _fail(self, code: str, message: str) -> PrimitiveResult:
        return self._set(PrimitiveState.FAILED, code, message)

    def _mark_cancelled(self) -> PrimitiveResult:
        if self.active:
            self._set(PrimitiveState.CANCELLED, 'cancelled', f'{self.name.capitalize()} cancelled')
        return self.result

    def _move(
        self,
        target: Pose,
        tolerances: MotionTolerances | None,
        state: PrimitiveState,
        message: str,
        rejected_code: str,
    ) -> PrimitiveResult:
        """Start one arm motion and enter ``state``, or fail with ``rejected_code``."""
        if tolerances is not None:
            self._arm.set_motion_tolerances(tolerances)
        if not self._arm.start_pose_motion(target, self._frame_id, self._timeout_sec):
            return self._fail(rejected_code, f'{message} was rejected')
        return self._running(state, message)

    def _command_gripper(
        self, width_m: float, state: PrimitiveState, message: str, rejected_code: str
    ) -> PrimitiveResult:
        """Start one gripper command and enter ``state``, or fail with ``rejected_code``."""
        assert self._grasp is not None
        profile = self._catalog.end_effectors[self._grasp.end_effector_profile]
        if not self._gripper.start_gripper_command(
            width_m, profile.default_max_effort_n, self._timeout_sec
        ):
            return self._fail(rejected_code, f'{message} command was rejected')
        return self._running(state, message)

    def _opening_width(self) -> float:
        assert self._grasp is not None
        profile = self._catalog.end_effectors[self._grasp.end_effector_profile]
        return min(profile.max_width_m, self._grasp.open_width_m)

    def _outcome(
        self, outcome: ControlResult, failed_code: str, failed_message: str
    ) -> PrimitiveResult | None:
        """Return the result to report for a running or failed command, else ``None``."""
        if outcome.status == ControlStatus.RUNNING:
            return self.result
        if outcome.status != ControlStatus.SUCCEEDED:
            return self._fail(failed_code, outcome.message or failed_message)
        return None
