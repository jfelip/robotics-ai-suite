# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Blocking helpers for ROS service calls made from worker threads."""

import time


def wait_for_future(future, timeout_s: float, poll_s: float) -> bool:
    """Poll ``future`` until it is done or ``timeout_s`` elapses; return whether it is done.

    The node is spun by an executor thread, so the calling worker thread just polls.
    """
    deadline = time.monotonic() + timeout_s
    while not future.done() and time.monotonic() < deadline:
        time.sleep(poll_s)
    return future.done()
