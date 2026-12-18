# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Translate policy targets into bounded commands for the existing gripper."""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class GripperCommand:
    """An output intent; stop never means opening the jaws."""

    mode: str
    value: float = 0.0


@dataclass(frozen=True)
class GripperTargetConfig:
    """Policy conversion and freshness limits, in SI units."""

    grasp_force_n: float = 35.0
    grasp_threshold: float = 0.5
    release_threshold: float = 0.6
    refresh_hz: float = 20.0
    target_timeout_s: float = 0.25
    state_timeout_s: float = 0.5

    def __post_init__(self) -> None:
        for name in ("grasp_force_n", "refresh_hz", "target_timeout_s", "state_timeout_s"):
            value = getattr(self, name)
            if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"gripper.{name} must be finite and positive")
        if not 0 <= self.grasp_threshold < self.release_threshold <= 1:
            raise ValueError("gripper thresholds must satisfy 0 <= grasp < release <= 1")
        if 1.0 / self.refresh_hz >= self.target_timeout_s:
            raise ValueError("gripper refresh period must be less than target_timeout_s")


class GripperTargets:
    """State machine owned and serialized by the calling ROS node.

    Fresh feedback cannot clear a fault. Only explicit activation can do so.
    Pausing exempts target age, but never feedback age, from the watchdog.
    """

    def __init__(self, config: GripperTargetConfig) -> None:
        self.config = config
        self.active = False
        self.fault = ""
        self._max_width = 0.0
        self._state_stamp: float | None = None
        self._target: float | None = None
        self._target_stamp = 0.0
        self._last_publish = -math.inf
        self._grasping = False

    def update_state(self, position: float, max_width: float, now: float) -> None:
        """Accept validated hardware geometry without inferring it from homing."""
        # Match the hardware node's -1 mm closed-jaw measurement tolerance.
        if (not math.isfinite(position) or not math.isfinite(max_width)
                or max_width <= 0 or not -1e-3 <= position <= max_width):
            self._state_stamp = None
            raise ValueError(
                f"Invalid gripper position/max_width feedback: "
                f"position={position!r} m, max_width={max_width!r} m"
            )
        self._max_width = max_width
        self._state_stamp = now

    def ready(self, now: float) -> bool:
        """Return whether a fresh hardware measurement is available."""
        return (
            self._state_stamp is not None
            and 0 <= now - self._state_stamp <= self.config.state_timeout_s
        )

    def activate(self, now: float) -> None:
        """Acquire local command ownership without issuing a motion command."""
        if not self.ready(now):
            raise RuntimeError("Cannot acquire gripper: state is stale or missing")
        self.active = True
        self.fault = ""
        self._target = None
        self._last_publish = -math.inf
        self._grasping = False

    def set_target(self, target: float, now: float) -> None:
        """Latch a fresh policy action; inactive owners cannot renew commands."""
        if not self.active:
            raise RuntimeError(self.fault or "Pi0.5 does not own gripper control")
        if not math.isfinite(target):
            raise ValueError("Gripper target must be finite")
        self._target = min(1.0, max(0.0, target))
        self._target_stamp = now

    def release(self) -> GripperCommand | None:
        """Relinquish ownership, requesting stop exactly once if owned."""
        owned = self.active
        self.active = False
        self._target = None
        self._grasping = False
        return GripperCommand("stop") if owned else None

    def fail(self, reason: str) -> GripperCommand | None:
        """Latch a fault and stop any owned output."""
        self.fault = reason
        return self.release()

    def poll(self, now: float, paused: bool = False) -> GripperCommand | None:
        """Return a bounded output or a one-shot fault stop."""
        if not self.active:
            return None
        if not self.ready(now):
            return self.fail("Gripper feedback stale or missing; explicit restart required")
        if self._target is None:
            return None
        if not paused and now - self._target_stamp > self.config.target_timeout_s:
            return self.fail("Gripper target stale; explicit restart required")
        if now - self._last_publish < 1.0 / self.config.refresh_hz:
            return None
        self._last_publish = now
        if not self._grasping and self._target <= self.config.grasp_threshold:
            self._grasping = True
        elif self._grasping and self._target >= self.config.release_threshold:
            self._grasping = False
        if self._grasping:
            return GripperCommand("effort", self.config.grasp_force_n)
        return GripperCommand("position", self._max_width * self._target)
