# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Time source that makes timeouts follow the node's ROS clock."""

import time
from collections.abc import Callable


def ros_time_source(node) -> Callable[[], float]:
    """Return a function giving the node's ROS time in seconds.

    The ROS clock follows ``/clock`` when ``use_sim_time`` is set, so timeouts
    behave the same on a real robot and in a simulation running slower than
    real time. Objects without a ROS clock fall back to the monotonic clock.
    """
    get_clock = getattr(node, 'get_clock', None)
    if get_clock is None:
        return time.monotonic
    clock = get_clock()
    return lambda: clock.now().nanoseconds * 1e-9
