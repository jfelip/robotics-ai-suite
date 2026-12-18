# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Standalone joint-space PID homing over a velocity command interface.

A minimal, ROS-free port of RPP's ``RobotArm.move_joints_pid`` (robot_arm_impl.py):
a smooth time-scaled joint trajectory is tracked by a P(ID) controller whose output
is a joint-velocity command. The publisher and the joint-state getter are injected so
this stays decoupled from rclpy and the ``RobotArm`` machinery and is unit-testable.

Publish the velocities to a forward velocity controller (e.g. RPP's
``arm_forward_velocity_controller``); it applies acceleration/jerk shaping and holds
the last command only for ``command_timeout`` seconds, so ``rate_hz`` must stay well
above ``1 / command_timeout``.
"""

from __future__ import annotations

import time
from collections.abc import Callable

import numpy as np


def _min_jerk_scale(tau: float) -> float:
    """Quintic ease-in/ease-out s(tau) in [0,1], zero velocity+acceleration at ends."""
    tau = min(1.0, max(0.0, tau))
    return tau * tau * tau * (10.0 + tau * (-15.0 + 6.0 * tau))


def interpolate(
    start: np.ndarray, end: np.ndarray, elapsed: float, total_time: float
) -> np.ndarray:
    """Smooth joint setpoint from ``start`` to ``end`` at ``elapsed`` seconds."""
    if total_time <= 0.0:
        return end.copy()
    return start + (end - start) * _min_jerk_scale(elapsed / total_time)


def move_joints_velocity_pid(
    publish_fn: Callable[[np.ndarray], None],
    get_q_fn: Callable[[], np.ndarray | None],
    target_q: np.ndarray | list[float],
    *,
    desired_time: float = 3.5,
    timeout: float = 20.0,
    gain_p: float = 2.0,
    gain_i: float = 0.0,
    gain_d: float = 0.0,
    iclamp: float = 0.01,
    desired_error: float = 0.01,
    rate_hz: float = 100.0,
    max_velocity: np.ndarray | float | None = None,
    should_continue: Callable[[], bool] | None = None,
    sleep_fn: Callable[[float], None] = time.sleep,
    now_fn: Callable[[], float] = time.monotonic,
) -> bool:
    """Drive the joints to ``target_q`` by publishing velocity commands.

    Tracks a min-jerk trajectory from the current pose to ``target_q`` over
    ``desired_time`` with a PID law (P-only by default), clamps to ``max_velocity``,
    and decelerates smoothly on success/timeout. Returns True once the L1 joint error
    drops below ``desired_error`` before ``timeout``; False on timeout, missing joint
    state, or external cancellation via ``should_continue``.
    """
    target = np.asarray(target_q, dtype=np.float64).reshape(-1)
    n = target.shape[0]
    start = get_q_fn()
    if start is None:
        return False
    start = np.asarray(start, dtype=np.float64).reshape(-1)
    if start.shape != target.shape:
        return False

    if timeout < desired_time:
        timeout = desired_time * 1.1
    if max_velocity is not None:
        max_velocity = np.abs(np.broadcast_to(np.asarray(max_velocity, dtype=np.float64), (n,)))

    period = 1.0 / rate_hz
    integral = np.zeros(n)
    velocities = np.zeros(n)
    t0 = now_fn()
    prev_error = target - start
    prev_t = t0

    while True:
        if should_continue is not None and not should_continue():
            _smooth_stop(publish_fn, velocities, sleep_fn, period)
            return False

        q = get_q_fn()
        if q is None:
            _smooth_stop(publish_fn, velocities, sleep_fn, period)
            return False
        q = np.asarray(q, dtype=np.float64).reshape(-1)

        elapsed = now_fn() - t0
        setpoint = interpolate(start, target, min(elapsed, desired_time), desired_time)
        error = setpoint - q
        dt = max(period, now_fn() - prev_t)
        integral = np.clip(integral + error * dt, -iclamp, iclamp)
        derivative = (error - prev_error) / dt
        velocities = gain_p * error + gain_i * integral + gain_d * derivative
        if max_velocity is not None:
            velocities = np.clip(velocities, -max_velocity, max_velocity)
        publish_fn(velocities.copy())

        if float(np.abs(target - q).sum()) <= desired_error:
            _smooth_stop(publish_fn, velocities, sleep_fn, period)
            return True
        if elapsed >= timeout:
            _smooth_stop(publish_fn, velocities, sleep_fn, period)
            return False

        prev_error = error
        prev_t = now_fn()
        sleep_fn(period)


def _smooth_stop(
    publish_fn: Callable[[np.ndarray], None],
    velocities: np.ndarray,
    sleep_fn: Callable[[float], None],
    period: float,
) -> None:
    """Decay the last command to zero so the shaper is left at rest."""
    velocities = np.asarray(velocities, dtype=np.float64).copy()
    for _ in range(200):
        if float(np.linalg.norm(velocities)) <= 1e-3:
            break
        velocities *= 0.8
        publish_fn(velocities.copy())
        sleep_fn(period)
    publish_fn(np.zeros_like(velocities))
