# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Signal statistics for the pass/fail checks: rates, derivatives, settling."""

from typing import Dict, Optional, Sequence

import numpy as np


def rate_stats(stamps: Sequence[float]) -> Dict[str, float]:
    """Rate and interval statistics of event times in seconds.

    Returns:
        ``count``, ``mean_hz`` (events over the elapsed time), and the interval
        ``mean``, ``std``, ``p99`` and ``max`` in seconds. Fewer than two events
        give a zero rate.
    """
    t = np.sort(np.asarray(stamps, dtype=float))
    if t.size < 2:
        return {'count': float(t.size), 'mean_hz': 0.0, 'interval_mean': 0.0,
                'interval_std': 0.0, 'interval_p99': 0.0, 'interval_max': 0.0}
    intervals = np.diff(t)
    elapsed = t[-1] - t[0]
    return {
        'count': float(t.size),
        'mean_hz': float((t.size - 1) / elapsed) if elapsed > 0.0 else 0.0,
        'interval_mean': float(intervals.mean()),
        'interval_std': float(intervals.std()),
        'interval_p99': float(np.percentile(intervals, 99)),
        'interval_max': float(intervals.max()),
    }


def moving_average(x: np.ndarray, window: int) -> np.ndarray:
    """Centred moving average along the first axis; the ends use what exists."""
    x = np.asarray(x, dtype=float)
    if window <= 1 or x.shape[0] < 2:
        return x.copy()
    kernel = np.ones(window) / window
    padded = np.concatenate([np.repeat(x[:1], window // 2, axis=0), x,
                             np.repeat(x[-1:], window - 1 - window // 2, axis=0)])
    if x.ndim == 1:
        return np.convolve(padded, kernel, mode='valid')
    return np.stack([np.convolve(padded[:, j], kernel, mode='valid')
                     for j in range(x.shape[1])], axis=1)


def derivative(t: Sequence[float], x: np.ndarray, smooth: int = 1) -> np.ndarray:
    """Time derivative of samples x(t), after a moving average of ``smooth`` samples.

    Repeated time stamps are dropped first, so derivatives stay finite.
    """
    t = np.asarray(t, dtype=float)
    x = np.asarray(x, dtype=float)
    keep = np.concatenate([[True], np.diff(t) > 1e-9])
    t, x = t[keep], x[keep]
    if t.size < 2:
        return np.zeros((0,) + x.shape[1:])
    x = moving_average(x, smooth)
    return np.gradient(x, t, axis=0)


def window(t: Sequence[float], x: np.ndarray, start: float, end: float) -> np.ndarray:
    """Samples of x with start <= t < end."""
    t = np.asarray(t, dtype=float)
    return np.asarray(x)[(t >= start) & (t < end)]


def sign_changes(x: Sequence[float], deadband: float) -> int:
    """Sign reversals of x, ignoring values within the deadband of zero."""
    signs = [np.sign(v) for v in np.asarray(x, dtype=float) if abs(v) > deadband]
    return int(sum(1 for a, b in zip(signs, signs[1:]) if a != b))


def max_step(x: np.ndarray) -> float:
    """Largest change between consecutive samples, over every component."""
    x = np.asarray(x, dtype=float)
    if x.shape[0] < 2:
        return 0.0
    return float(np.abs(np.diff(x, axis=0)).max())


def settle_time(t: Sequence[float], error: Sequence[float], tolerance: float
                ) -> Optional[float]:
    """First time after which |error| stays within tolerance, or None."""
    t = np.asarray(t, dtype=float)
    inside = np.abs(np.asarray(error, dtype=float)) <= tolerance
    if not inside.size or not inside[-1]:
        return None
    outside = np.flatnonzero(~inside)
    return float(t[0] if outside.size == 0 else t[outside[-1] + 1])
