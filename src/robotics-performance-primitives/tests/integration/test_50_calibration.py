# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Online calibration: bumped pole cameras are found and re-calibrated.

The pole cameras are simulator bodies. A test moves them with set_body_pose, as
a bump would, and the calibration must accept the new poses. The rest of the
stack sees the cameras only through the calibrated TF, as on the real robot.
"""

import time

import numpy as np
import pytest

from harness import config as suite_config
from harness.geometry import angle_between, quat_from_rpy, quat_multiply
from harness.perception import class_of, match_tracks

pytestmark = pytest.mark.live

MOVES = suite_config.load()['scenarios']['calibration_moves']


def moved_pose(world, offset, yaw):
    """World pose shifted by a world-axis offset and turned about world z."""
    return (world[0] + np.asarray(offset, float),
            quat_multiply(quat_from_rpy(0.0, 0.0, yaw), world[1]))


def pose_error(session, camera, truth):
    accepted = session.camera_accepted_pose(camera)
    return (float(np.linalg.norm(accepted[0] - truth[0])), angle_between(accepted[1], truth[1]))


def test_initial_calibration_matches_the_cameras(clean, evidence):
    session = clean
    limits = session.limits['calibration']
    for camera, error in session.calibration_errors().items():
        ok = isinstance(error, tuple)
        evidence.check(f'{camera} accepted pose available', ok, error, 'TF lookup')
        if ok:
            evidence.at_most(f'{camera} position error', error[0],
                             limits['initial_position_tolerance_m'])
            evidence.at_most(f'{camera} rotation error', error[1],
                             limits['initial_rotation_tolerance_rad'])
    assert not evidence.failures, evidence.summary()


@pytest.mark.parametrize('move', MOVES, ids=[m['name'] for m in MOVES])
def test_moved_cameras_are_recalibrated(clean, evidence, move):
    session = clean
    limits = session.limits['calibration']
    poles = session.plans['cameras']['poles']
    before = {camera: session.camera_accepted_pose(camera) for camera in poles}
    originals = {}
    for camera, change in move['cameras'].items():
        world = session.sim.object_pose(camera)
        originals[camera] = world
        session.moved.append(camera)
        session.sim.set_body_pose(camera, *moved_pose(world, change['offset'], change['yaw']))
    time.sleep(1.0)  # the simulation state shows the moved poles
    truth = {camera: session.camera_truth(camera) for camera in move['cameras']}

    moved_tol = limits['moved_position_tolerance_m']

    def recalibrated():
        errors = {}
        for camera in move['cameras']:
            try:
                errors[camera] = pose_error(session, camera, truth[camera])
            except Exception:  # noqa: BLE001 (TF momentarily missing while re-accepting)
                return None
        return errors if all(e[0] <= moved_tol['pass_max']
                             and e[1] <= limits['moved_rotation_tolerance_rad']
                             for e in errors.values()) else None

    start = time.monotonic()
    errors = session.ros.wait_for(recalibrated, limits['reaccept_timeout_s'], period=1.0)
    waited = time.monotonic() - start
    final_errors = errors or {c: pose_error(session, c, truth[c]) for c in move['cameras']}
    for camera, (pos_err, rot_err) in final_errors.items():
        evidence.graded(
            f'{camera} moved position error', pos_err,
            moved_tol['pass_max'], moved_tol['warn_max'],
            reason=(f"moved camera re-calibration exceeded {moved_tol['pass_max']} m target "
                    f"within {limits['reaccept_timeout_s']} s "
                    f"(within {moved_tol['warn_max']} m ceiling)"),
            details={'waited_s': waited},
        )
        evidence.at_most(
            f'{camera} moved rotation error', rot_err,
            limits['moved_rotation_tolerance_rad'],
            details={'waited_s': waited},
        )
    for camera in poles:
        if camera in move['cameras']:
            continue
        change = float(np.linalg.norm(session.camera_accepted_pose(camera)[0]
                                      - before[camera][0]))
        evidence.at_most(f'{camera} (not moved) accepted pose change', change,
                         limits['unmoved_change_max_m'])

    body = session.plans['semantic']['downstream_object']
    goal = session.sim.in_base(session.sim.object_pose(body))[0]
    time.sleep(3.0)
    matched = match_tracks(session.tracks.latest() or [], {body: goal})
    evidence.at_most(f'{body} semantic position error after re-calibration',
                     matched[body][1], limits['downstream_position_tolerance_m'],
                     details={'class': class_of(body)})

    for camera, world in originals.items():
        session.sim.set_body_pose(camera, *world)
    session.moved.clear()
    restored = session.ros.wait_for(session.calibration_consistent,
                                    limits['reaccept_timeout_s'], period=1.0)
    restored_errors = session.calibration_errors()
    if restored:
        evidence.check('restored cameras re-calibrated', True, restored_errors,
                       f"<= {limits['initial_position_tolerance_m']} m")
    else:
        warn_max = limits['initial_position_tolerance_m'] * 1.5
        for camera, err in restored_errors.items():
            ok = isinstance(err, tuple)
            evidence.check(f'{camera} restored pose available', ok, err, 'TF lookup')
            if ok:
                evidence.graded(
                    f'{camera} restored position error', err[0],
                    limits['initial_position_tolerance_m'], warn_max,
                    reason=(f"restored camera calibration exceeded "
                            f"{limits['initial_position_tolerance_m']} m target within "
                            f"{limits['reaccept_timeout_s']} s (within {warn_max} m baseline)"),
                )
                evidence.at_most(f'{camera} restored rotation error', err[1],
                                 limits['initial_rotation_tolerance_rad'] * 1.5)
    assert not evidence.failures, evidence.summary()
