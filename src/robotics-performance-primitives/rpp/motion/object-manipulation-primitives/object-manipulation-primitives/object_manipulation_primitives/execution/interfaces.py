# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Manipulation lifecycle, controller ports and structured outcomes."""

from dataclasses import dataclass
from enum import Enum
from typing import NamedTuple, Protocol

from object_manipulation_primitives.catalog.models import Pose


class ControlStatus(Enum):
    """State of one non-blocking low-level command."""

    RUNNING = 'running'
    SUCCEEDED = 'succeeded'
    FAILED = 'failed'
    CANCELLED = 'cancelled'


@dataclass(frozen=True)
class ControlResult:
    """Result from one bounded arm or gripper controller tick."""

    status: ControlStatus
    message: str = ''
    progress: float | None = None


class PrimitiveState(Enum):
    """Externally observable manipulation primitive lifecycle."""

    IDLE = 'idle'
    PREPARING = 'preparing'
    MOVING_TO_PREGRASP = 'moving_to_pregrasp'
    APPROACHING = 'approaching'
    ACTUATING = 'actuating'
    RETREATING = 'retreating'
    SUCCEEDED = 'succeeded'
    FAILED = 'failed'
    CANCELLED = 'cancelled'


TERMINAL_STATES = frozenset((
    PrimitiveState.IDLE,
    PrimitiveState.SUCCEEDED,
    PrimitiveState.FAILED,
    PrimitiveState.CANCELLED,
))


class MotionTolerances(NamedTuple):
    """Completion tolerances of one Cartesian motion phase."""

    position_m: float
    xy_position_m: float
    rotation_rad: float


@dataclass(frozen=True)
class HeldObjectContext:
    """Catalog identity needed to place an object after picking it."""

    object_id: str
    grasp_id: str
    end_effector_profile: str


@dataclass(frozen=True)
class PrimitiveResult:
    """Structured manipulation result suitable for a behavior-tree port."""

    state: PrimitiveState
    code: str
    message: str
    held_object: HeldObjectContext | None = None


class ArmMotionController(Protocol):
    """Narrow non-blocking Cartesian arm controller port."""

    def set_motion_tolerances(self, tolerances: MotionTolerances) -> None:
        """Set the completion tolerances of the next motion."""

    def start_pose_motion(self, target: Pose, frame_id: str, timeout_sec: float) -> bool:
        """Start one Cartesian move and return whether it was accepted."""

    def transition_pose_motion(
        self, target: Pose, frame_id: str, timeout_sec: float, *, speed_scale: float = 1.0
    ) -> bool:
        """Retarget a Cartesian move while preserving motion state."""

    def tick_pose_motion(self, stop_on_reach: bool = True) -> ControlResult:
        """Advance or inspect the active Cartesian move."""

    def cancel_pose_motion(self) -> None:
        """Cancel the active Cartesian move if one exists."""


class GripperController(Protocol):
    """Narrow non-blocking gripper command port."""

    def start_gripper_command(
        self, width_m: float, max_effort_n: float, timeout_sec: float
    ) -> bool:
        """Start one gripper command and return whether it was accepted."""

    def tick_gripper_command(self) -> ControlResult:
        """Advance or inspect the active gripper command."""

    def gripper_settled(self) -> bool:
        """Whether the gripper reports that it stopped after the last command."""

    def publish_gripper_hold(self) -> None:
        """Republish the current gripper command while the arm changes targets."""

    def cancel_gripper_command(self) -> None:
        """Cancel the active gripper command if one exists."""
