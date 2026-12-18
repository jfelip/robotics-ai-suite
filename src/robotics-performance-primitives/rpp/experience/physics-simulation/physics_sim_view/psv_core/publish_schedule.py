# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Fixed-rate publish slots for the simulated cameras."""

import math
from typing import Dict


class PublishSchedule:
    """Tracks one fixed-rate publish slot per key.

    A key's slot is taken when the render loop reaches it, and the next slot then moves one
    period on. A loop that stalls past a slot does not queue the missed slots: the next slot
    is set one period after the current time, so there is no burst. Keys sharing the same
    rate align to a common slot phase so multi-camera cohorts share one simulation state.
    """

    def __init__(self) -> None:
        self._next_slot: Dict[str, float] = {}
        self._rate_anchor: Dict[float, float] = {}

    def due(self, key: str, rate_hz: float, now: float) -> bool:
        """Return True when the key's slot is due at ``now``, and advance the slot if so.

        Args:
            key: Name of the publisher, for example a camera.
            rate_hz: Publish rate in Hz. Must be positive.
            now: Current time in seconds, on a monotonic clock.

        Raises:
            ValueError: If ``rate_hz`` is not positive.
        """
        if rate_hz <= 0.0:
            raise ValueError(f"publish rate must be positive, got {rate_hz}")
        period = 1.0 / rate_hz
        if key not in self._next_slot:
            anchor = self._rate_anchor.get(rate_hz)
            if anchor is None:
                self._rate_anchor[rate_hz] = now
                next_slot = now
            else:
                steps = math.ceil((now - anchor) / period - 1e-9)
                next_slot = anchor + max(steps, 0) * period
        else:
            next_slot = self._next_slot[key]
        if now + 1e-9 < next_slot:
            self._next_slot[key] = next_slot
            return False
        following = next_slot + period
        if following > now + 1e-9:
            self._next_slot[key] = following
        else:
            self._next_slot[key] = now + period
            self._rate_anchor[rate_hz] = now
        return True
