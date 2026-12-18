# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Integrate fresh PEG-filtered joint velocity into a position target."""

from __future__ import annotations

import math

import numpy as np


class FilteredQdotIntegrator:
    """Integrate the latest filtered 7-joint qdot into a clamped position target.

    A qdot older than ``timeout_s`` is ignored, and each integration step is capped at
    ``max_dt`` so a stalled timer cannot produce a large jump.
    """

    def __init__(self, *, timeout_s: float, max_dt: float) -> None:
        if not math.isfinite(timeout_s) or timeout_s < 0.0:
            raise ValueError("timeout_s must be finite and >= 0")
        if not math.isfinite(max_dt) or max_dt <= 0.0:
            raise ValueError("max_dt must be finite and > 0")
        self._timeout_s = float(timeout_s)
        self._max_dt = float(max_dt)
        self._qdot: np.ndarray | None = None
        self._qdot_time: float | None = None
        self._previous_time: float | None = None

    def reset_clock(self) -> None:
        self._previous_time = None

    def latch(self, qdot: np.ndarray, *, now: float) -> None:
        values = np.asarray(qdot, dtype=np.float64).reshape(-1)
        if values.shape != (7,) or not np.isfinite(values).all():
            raise ValueError("filtered qdot must contain exactly 7 finite values")
        if not math.isfinite(now):
            raise ValueError("latch timestamp must be finite")
        self._qdot = values.copy()
        self._qdot_time = float(now)

    def age(self, *, now: float) -> float | None:
        if self._qdot_time is None:
            return None
        return max(0.0, float(now) - self._qdot_time)

    def integrate(
        self,
        q: np.ndarray,
        position_min: np.ndarray,
        position_max: np.ndarray,
        *,
        now: float,
    ) -> np.ndarray:
        values = np.asarray(q, dtype=np.float64).reshape(-1)
        lower = np.asarray(position_min, dtype=np.float64).reshape(-1)
        upper = np.asarray(position_max, dtype=np.float64).reshape(-1)
        if values.shape != (7,) or lower.shape != (7,) or upper.shape != (7,):
            raise ValueError("q and position limits must contain exactly 7 values")
        if not (np.isfinite(values).all() and np.isfinite(lower).all()
                and np.isfinite(upper).all()):
            raise ValueError("q and position limits must be finite")
        if not math.isfinite(now):
            raise ValueError("integration timestamp must be finite")

        clipped = np.clip(values, lower, upper)
        current_time = float(now)
        previous_time = self._previous_time
        self._previous_time = current_time
        if previous_time is None:
            return clipped

        dt = min(max(current_time - previous_time, 0.0), self._max_dt)
        age = self.age(now=current_time)
        stale = age is not None and age > self._timeout_s and not math.isclose(
            age, self._timeout_s, rel_tol=1e-9, abs_tol=1e-12
        )
        if self._qdot is None or age is None or stale:
            return clipped
        return np.clip(clipped + self._qdot * dt, lower, upper)
