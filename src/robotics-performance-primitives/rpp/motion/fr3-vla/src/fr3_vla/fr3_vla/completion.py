# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Pick-and-place completion detection from measured gripper + joint signals.

Kept free of ROS/physicalai imports so the FSM is unit-testable in isolation.
"""

from __future__ import annotations

import time

import numpy as np


class CompletionDetector:
    """Detect pick-and-place completion from measured gripper + joint signals.

    FSM: ARMED -> GRASPED (gripper closed and held) -> carried (arm moved far
    enough while grasped) -> SETTLING (released after carry) -> DONE (joints
    quiescent for the dwell). All thresholds are joint-space, so no TF/FK is
    needed. A carry-displacement gate rejects a close->open that never moved
    (a failed grasp/regrasp in place).

    The settle check compares an EMA-smoothed joint speed against the threshold
    so per-tick encoder noise (amplified by 1/dt at 15 Hz) does not repeatedly
    reset the quiescence dwell. ``drain_events`` and ``metrics`` expose why the
    FSM did or did not advance so thresholds can be tuned from real runs.
    """

    def __init__(self, cfg: dict, *, fps: float) -> None:
        self._dt = 1.0 / fps
        self._close = float(cfg.get("close_threshold", 0.3))
        self._release = float(cfg.get("release_threshold", 0.45))
        self._carry_min_dist = float(cfg.get("carry_min_dist_rad", 0.5))
        self._settle_eps = float(cfg.get("settle_eps_rad_s", 0.1))
        self._settle_reset_eps = float(cfg.get("settle_reset_eps_rad_s", 0.5))
        self._settle_time = float(cfg.get("settle_time_s", 1.5))
        self._grasp_hold = float(cfg.get("grasp_hold_s", 0.3))
        self._min_run_time = float(cfg.get("min_run_time_s", 3.0))
        self._speed_ema_alpha = float(cfg.get("speed_ema_alpha", 0.4))
        self._state = "ARMED"
        self._q_prev: np.ndarray | None = None
        self._q_at_grasp: np.ndarray | None = None
        self._carried = False
        self._grasp_since: float | None = None
        self._settle_since: float | None = None
        self._settle_anchor: np.ndarray | None = None
        self._t0: float | None = None
        self._speed_ema = 0.0
        self._carry_dist = 0.0
        self._carry_dist_max = 0.0
        self._events: list[str] = []
        self._last_event = "armed"

    @property
    def state(self) -> str:
        return self._state

    @property
    def last_event(self) -> str:
        return self._last_event

    def _log(self, msg: str) -> None:
        self._events.append(msg)
        self._last_event = msg

    def drain_events(self) -> list[str]:
        """Return and clear human-readable transition/notes since the last call."""
        out = self._events
        self._events = []
        return out

    def metrics(self) -> dict:
        return {
            "state": self._state,
            "speed_ema": round(self._speed_ema, 4),
            "carry_dist": round(self._carry_dist, 4),
            "carry_dist_max": round(self._carry_dist_max, 4),
            "carried": self._carried,
        }

    def _reset_to_armed(self, reason: str) -> None:
        self._log(f"{self._state}->ARMED ({reason})")
        self._state = "ARMED"
        self._q_at_grasp = None
        self._carried = False
        self._carry_dist = 0.0
        self._carry_dist_max = 0.0
        self._grasp_since = None
        self._settle_since = None
        self._settle_anchor = None

    def update(self, grip_norm: float, arm_q: np.ndarray, *, now: float | None = None) -> bool:
        """Advance the FSM with one measurement; return True once the place is complete."""
        now = time.monotonic() if now is None else now
        if self._t0 is None:
            self._t0 = now
        speed = 0.0
        if self._q_prev is not None:
            speed = float(np.linalg.norm(arm_q - self._q_prev)) / self._dt
        self._q_prev = np.asarray(arm_q, dtype=np.float64).copy()
        self._speed_ema = (
            (1.0 - self._speed_ema_alpha) * self._speed_ema + self._speed_ema_alpha * speed
        )

        if self._state == "ARMED":
            self._update_armed(grip_norm, now)
        elif self._state == "GRASPED":
            self._update_grasped(grip_norm)
        elif self._state == "SETTLING":
            return self._update_settling(grip_norm, arm_q, now)
        return False

    def _update_armed(self, grip_norm: float, now: float) -> None:
        closed = grip_norm < self._close
        if not closed:
            self._grasp_since = None
        elif self._grasp_since is None:
            self._grasp_since = now
        elif now - self._grasp_since >= self._grasp_hold:
            self._q_at_grasp = self._q_prev.copy()
            self._carried = False
            self._carry_dist = 0.0
            self._carry_dist_max = 0.0
            self._state = "GRASPED"
            self._log(f"ARMED->GRASPED (grip={grip_norm:.2f})")

    def _update_grasped(self, grip_norm: float) -> None:
        if self._q_at_grasp is not None:
            self._carry_dist = float(np.linalg.norm(self._q_prev - self._q_at_grasp))
            self._carry_dist_max = max(self._carry_dist_max, self._carry_dist)
            if not self._carried and self._carry_dist > self._carry_min_dist:
                self._carried = True
                self._log(f"carried (dist={self._carry_dist:.2f} rad)")
        opened = grip_norm > self._release
        if not opened:
            return
        if self._carried:
            self._state = "SETTLING"
            self._settle_since = None
            self._speed_ema = 0.0  # judge stillness on post-release motion only
            self._log(f"GRASPED->SETTLING (grip={grip_norm:.2f})")
        else:
            self._reset_to_armed(
                f"released without carry (max_dist={self._carry_dist_max:.2f}<"
                f"{self._carry_min_dist:.2f})"
            )

    def _update_settling(self, grip_norm: float, arm_q: np.ndarray, now: float) -> bool:
        # The place already happened (carry confirmed). Complete on a sustained
        # still + open-hand dwell. Small post-drop drift is common on the FR3 and
        # should not restart the dwell; only a larger excursion away from the
        # settled pose cancels the completion countdown.
        if self._settle_anchor is None:
            self._settle_anchor = np.asarray(self._q_prev, dtype=np.float64).copy()
        residual_dist = float(np.linalg.norm(arm_q - self._settle_anchor))
        if residual_dist > self._settle_reset_eps:
            self._settle_since = None
            self._settle_anchor = np.asarray(arm_q, dtype=np.float64).copy()
            return False
        opened = grip_norm > self._release
        if not opened:
            return False
        still = (
            self._speed_ema <= self._settle_eps
            or residual_dist <= self._settle_reset_eps * 0.25
        )
        if not still:
            self._settle_since = None
            return False
        if self._settle_since is None:
            self._settle_since = now
            return False
        if now - self._settle_since >= self._settle_time and now - self._t0 >= self._min_run_time:
            self._log(
                f"SETTLING->DONE (settled {self._settle_time:.1f}s, "
                f"speed_ema={self._speed_ema:.3f}, residual={residual_dist:.3f})"
            )
            return True
        return False
