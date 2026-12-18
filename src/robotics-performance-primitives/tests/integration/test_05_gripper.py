# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""The gripper opens and closes on command, and reports the width before the next motion."""

import time

import pytest
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

pytestmark = pytest.mark.live


def finger_sample(message, joint):
    """(stamp in s, position, velocity) of one finger joint in a JointState, or None."""
    if joint not in message.name:
        return None
    index = message.name.index(joint)
    stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
    return stamp, message.position[index], message.velocity[index]


def move_fingers(recorder, publisher, target, limits):
    """Command a finger width; time the fingers reaching it and stopping there.

    The width is republished at 10 Hz, as the action executor does, so a command sent before
    the simulator's subscriber connects is not the only one.
    """
    start = time.monotonic()
    deadline = start + limits['state_timeout_s']
    last_width = None
    while time.monotonic() < deadline:
        publisher.publish(Float64(data=float(target)))
        for _, sample in recorder.since(start):
            if sample is None:
                continue
            _, position, velocity = sample
            last_width = 2.0 * position
            if (abs(last_width - target) <= limits['width_tolerance_m']
                    and abs(velocity) <= limits['still_speed_max_rad_s']):
                return {'settled_s': time.monotonic() - start, 'width_m': last_width,
                        'target_m': target}
        time.sleep(0.1)
    return {'settled_s': None, 'width_m': last_width, 'target_m': target}


def test_gripper_opens_and_closes(clean, evidence):
    session = clean
    limits = session.limits['gripper']
    plan = session.plans['gripper']
    topics = session.plans['topics']
    publisher = session.ros.node.create_publisher(Float64, topics['gripper_command'], 10)
    session.ros.wait_for(lambda: publisher.get_subscription_count() > 0, limits['state_timeout_s'])
    gripper_nodes = sorted(name for name in session.ros.node_names() if 'gripper' in name)
    evidence.check('gripper command has a subscriber', publisher.get_subscription_count() > 0,
                   publisher.get_subscription_count(), '> 0', details={'nodes': gripper_nodes})
    fingers = session.ros.record(
        topics['joint_states'], JointState, maxlen=20000,
        transform=lambda message: finger_sample(message, plan['finger_joint']))
    session.ros.wait_for(lambda: fingers.latest() is not None, limits['state_timeout_s'])
    steps = [('open', plan['open_width_m']), ('close', plan['closed_width_m']),
             ('open again', plan['open_width_m'])]
    for name, target in steps:
        result = move_fingers(fingers, publisher, target, limits)
        evidence.check(f'{name}: fingers reach {target:.3f} m and stop',
                       result['settled_s'] is not None, result['width_m'], target,
                       details=result)
        if result['settled_s'] is not None:
            evidence.at_most(f'{name}: settle time (s)', result['settled_s'],
                             limits['settle_max_s'])
    assert not evidence.failures, evidence.summary()
