# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""VLA manipulation: the fine-tuned pi0.5 policy puts the red cube into the teal bowl.

The stack runs the VLA with the cube task (rpp_host_demo.py --vla-task). The cube is
spawned for this test. Rollouts are stochastic, so the test makes N attempts and passes
when at least one succeeds; the success rate is recorded.
"""

import time

import numpy as np
import pytest

from harness import config as suite_config

pytestmark = pytest.mark.live

IDENTITY = np.array([0.0, 0.0, 0.0, 1.0])
PLANS = suite_config.load()['scenarios']
CASES = PLANS['vla_scenarios']


def in_bowl(session, cube, bowl, limits):
    """Whether the cube rests inside the bowl: (success, details)."""
    sample = session.sim.state()
    cube_pos = session.sim.object_pose(cube, sample=sample)[0]
    bowl_pos = session.sim.object_pose(bowl, sample=sample)[0]
    radial = float(np.linalg.norm(cube_pos[:2] - bowl_pos[:2]))
    height = float(cube_pos[2] - bowl_pos[2])
    now = time.monotonic()
    speeds = session.sim.body_speeds(cube, now - limits['rest_s'], now)
    still = bool(speeds.size) and float(speeds.max()) <= limits['rest_speed_max']
    ok = radial <= limits['bowl_inner_radius_m'] and height <= limits['bowl_height_max_m'] \
        and still
    return ok, {'radial_m': radial, 'height_m': height, 'still': still}


@pytest.mark.parametrize('case', CASES, ids=[c['name'] for c in CASES])
def test_vla_puts_the_red_cube_in_the_teal_bowl(clean, evidence, case):
    session = clean
    if not session.has_vla:
        pytest.skip(f'the {session.target} target has no VLA runtime; run --target split')
    limits = session.limits['vla']
    plan = {**PLANS['vla'], **case}
    session.select_mode(plan['mode'])
    session.park(plan['park'])
    cube, bowl = plan['cube_name'], plan['bowl_body']
    world = session.sim.to_world((np.asarray(plan['cube_position'], float), IDENTITY))
    session.spawned[cube] = session.sim.add_body(cube, plan['cube_urdf'], world[0], world[1])
    # add_body places the centre of mass; the cube's frame is its bottom face.
    session.sim.set_body_pose(cube, world[0], world[1])
    bowl_start = session.sim.object_pose(bowl)
    time.sleep(2.0)

    attempts = []
    for attempt in range(int(limits['attempts'])):
        if attempt:
            session.sim.set_body_pose(cube, world[0], world[1])
            session.sim.set_body_pose(bowl, *bowl_start)
            # A joint reset, not a teleop drive: the teleop enables PEG's differential IK, and
            # the executor then loses its velocity shaping, so the next start cannot hand off.
            left = session.restore_home_joints()
            evidence.note(f'attempt {attempt} return home', {'joints_left_rad': left})
            time.sleep(2.0)
        started, message = session.vla.start()
        start = time.monotonic()
        result = {'started': started, 'message': message}
        success = False
        details = {}
        travel = 0.0  # farthest the end effector got from home: did the policy move the arm
        if started:
            deadline = start + limits['attempt_timeout_s']
            while time.monotonic() < deadline:
                success, details = in_bowl(session, cube, bowl, limits)
                travel = max(travel, float(np.linalg.norm(session.driver.ee_pose()[0]
                                                          - session.home[0])))
                if success:
                    break
                time.sleep(1.0)
        final = session.vla.stop()
        result.update(success=success, details=details, duration_s=time.monotonic() - start,
                      max_ee_offset_m=travel, vla_state=final.get('state'),
                      vla_event=final.get('event'))
        attempts.append(result)
        evidence.note(f'attempt {attempt}', result)

    successes = sum(1 for a in attempts if a['success'])
    evidence.note('success rate', successes / max(len(attempts), 1))
    evidence.check('VLA attempts started', all(a['started'] for a in attempts),
                   [a['message'] for a in attempts], 'all started')
    evidence.at_least('successful attempts', successes, 1,
                      details={'attempts': len(attempts), 'task': plan['task']})
    assert not evidence.failures, evidence.summary()
