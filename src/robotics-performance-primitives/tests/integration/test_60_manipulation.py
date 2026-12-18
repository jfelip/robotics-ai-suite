# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Scripted manipulation: the coordinator picks an apple and places it in the blue area."""

import time

import numpy as np
import pytest

from harness.peg import diagnostics_summary
from harness.perception import class_of
from harness.sim import offending_contacts

pytestmark = pytest.mark.live


def resting_inside(session, body, area_body, size_xy, rest_s, speed_max):
    """Whether a body lies inside an area's footprint and is still over rest_s."""
    sample = session.sim.state()
    position = session.sim.object_pose(body, sample=sample)[0]
    centre = session.sim.object_pose(area_body, sample=sample)[0]
    inside = bool(np.all(np.abs(position[:2] - centre[:2]) <= np.asarray(size_xy) / 2.0))
    now = time.monotonic()
    speeds = session.sim.body_speeds(body, now - rest_s, now)
    still = bool(speeds.size) and float(speeds.max()) <= speed_max
    return inside, still, position


def test_apple_pick_and_place(clean, evidence):
    session = clean
    limits = session.limits['manipulation']
    plan = session.plans['manipulation']
    session.modes.switch('joint_velocity_esdf')
    session.coordinator.request(plan['object'], plan['placement_area'])
    start = time.monotonic()
    pick = session.coordinator.operate('pick', 'HELD', limits['pick_timeout_s'])
    evidence.check('pick held the object', pick['accepted'] and pick['state'] == 'HELD',
                   pick['state'], 'HELD', details=pick)
    if pick['state'] == 'HELD':
        place = session.coordinator.operate('place', 'IDLE', limits['place_timeout_s'])
        evidence.check('place finished', place['accepted'] and place['state'] == 'IDLE',
                       place['state'], 'IDLE', details=place)
    time.sleep(limits['rest_s'] + 0.5)
    end = time.monotonic()

    apples = [b for b in session.sim.state().links if class_of(b) == plan['object']]
    placed = {}
    for apple in apples:
        inside, still, position = resting_inside(session, apple, plan['area_body'],
                                                 plan['area_size_xy'], limits['rest_s'],
                                                 limits['rest_speed_max'])
        placed[apple] = {'inside': inside, 'still': still, 'position': position}
    evidence.check(f"an {plan['object']} rests in {plan['area_body']}",
                   any(p['inside'] and p['still'] for p in placed.values()), placed, 'one')

    allowed = apples + [plan['area_body']]
    contacts = offending_contacts(session.sim.states.since(start, end),
                                  session.plans['sim']['robot_body'],
                                  session.limits['peg']['contact_force_min_n'], allowed,
                                  ignored=session.plans['sim'].get('structural_contacts', []))
    evidence.check('no robot contact with the table, poles or itself', not contacts,
                   len(contacts), 0,
                   details=sorted({(c.body_a, c.link_a, c.body_b, c.link_b)
                                   for _, c in contacts})[:10])
    summary = diagnostics_summary((t, v) for t, v in session.peg.diagnostics.since(start, end)
                                  if v)
    # The action-chunk executor ramps PEG down at the end of each operation, by design: those
    # windows are reported, not failed. PEG enters a safety recovery only on a fault.
    evidence.note('PEG ramped down (end of an operation)', summary['inactive_windows'])
    evidence.check('PEG had no safety recovery', summary['recovery_windows'] == 0,
                   summary['recovery_windows'], 0)
    evidence.note('duration_s', end - start)
    assert not evidence.failures, evidence.summary()
