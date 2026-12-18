# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import pytest

from psv_core.publish_schedule import PublishSchedule


def _run(schedule, rate_hz, loop_hz, seconds):
    """Drive a schedule from a loop at loop_hz and count the publishes."""
    loop_period = 1.0 / loop_hz
    now = 0.0
    published = 0
    while now < seconds:
        if schedule.due('cam', rate_hz, now):
            published += 1
        now += loop_period
    return published


def test_rate_is_exact_when_loop_is_faster():
    published = _run(PublishSchedule(), rate_hz=30.0, loop_hz=45.0, seconds=60.0)
    assert published == pytest.approx(30.0 * 60.0, abs=1)


def test_loop_slower_than_rate_publishes_every_tick():
    published = _run(PublishSchedule(), rate_hz=30.0, loop_hz=20.0, seconds=10.0)
    assert published == pytest.approx(20.0 * 10.0, abs=1)


def test_stall_does_not_burst():
    schedule = PublishSchedule()
    assert schedule.due('cam', 10.0, 0.0)
    assert not schedule.due('cam', 10.0, 0.05)
    # After a 2 s stall, one publish is due, and the next slot is one period later.
    assert schedule.due('cam', 10.0, 2.0)
    assert not schedule.due('cam', 10.0, 2.05)
    assert schedule.due('cam', 10.0, 2.1)


def test_keys_have_independent_slots():
    schedule = PublishSchedule()
    assert schedule.due('a', 10.0, 0.0)
    assert schedule.due('b', 10.0, 0.0)
    assert not schedule.due('a', 10.0, 0.05)


def test_same_rate_keys_align_when_started_staggered():
    schedule = PublishSchedule()
    assert schedule.due('cam1', 10.0, 0.0)
    # cam2 subscribes mid-period: it waits for cam1's next slot instead of drifting out of phase.
    assert not schedule.due('cam2', 10.0, 0.05)
    assert schedule.due('cam1', 10.0, 0.1)
    assert schedule.due('cam2', 10.0, 0.1)


def test_non_positive_rate_is_rejected():
    with pytest.raises(ValueError):
        PublishSchedule().due('cam', 0.0, 0.0)
