# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""The cleanup brings the arm home: teleop, then the joints if teleop left them off."""

import pytest

from harness.session import HOME_JOINT_TOLERANCE_RAD, Session


class FakeSession(Session):
    """A session whose motion and joint state are scripted; no ROS."""

    def __init__(self, offsets, teleop_error=None):
        self.offsets = list(offsets)  # joint offsets read in order; the last one repeats
        self.teleop_error = teleop_error
        self.calls = []

    def joint_offset(self):
        self.calls.append('offset')
        return self.offsets.pop(0) if len(self.offsets) > 1 else self.offsets[0]

    def drive_home(self):
        self.calls.append('teleop')
        if self.teleop_error is not None:
            raise self.teleop_error

    def restore_home_joints(self):
        self.calls.append('reset')
        self.offsets = [0.0]
        return 0.0

    def enable_peg(self, timeout=10.0):
        self.calls.append('peg')


def test_joints_near_home_and_teleop_leaves_them_near_home_need_no_reset():
    session = FakeSession([0.01, 0.02])
    session.return_home()
    assert session.calls.count('teleop') == 1
    assert 'reset' not in session.calls


def test_teleop_that_leaves_the_null_space_off_is_followed_by_a_joint_reset():
    session = FakeSession([0.01, 0.33])
    report = {}
    session.return_home(report)
    assert session.calls.index('teleop') < session.calls.index('reset') < session.calls.index('peg')
    assert session.calls.count('reset') == 1
    assert report['joints after teleop'] == pytest.approx(0.33)


def test_joints_far_from_home_are_reset_before_teleop():
    session = FakeSession([HOME_JOINT_TOLERANCE_RAD + 0.5])
    session.return_home()
    assert 'teleop' not in session.calls
    assert session.calls.index('reset') < session.calls.index('peg')


def test_a_failed_teleop_falls_back_to_the_joint_reset():
    session = FakeSession([0.01], teleop_error=TimeoutError('no answer'))
    report = {}
    session.return_home(report)
    assert session.calls.index('teleop') < session.calls.index('reset') < session.calls.index('peg')
    assert report['teleop home'] == 'no answer'


def test_joints_that_stay_off_after_the_reset_are_dirty():
    class Stuck(FakeSession):
        def restore_home_joints(self):
            self.calls.append('reset')
            return 0.4

    session = Stuck([0.01, 0.33])
    with pytest.raises(Exception, match='still 0.400 rad'):
        session.return_home()
