# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Acceptance test of the calibration persistence of the online camera calibration node."""

import math

from online_camera_calibration_rig import (
    BASE_FRAME, CAMERAS, calibration_node, CalibrationRig, require_online_camera_calibration,
    rig_config,
)

SHARE = require_online_camera_calibration()

import yaml  # noqa: E402


def translation(transform):
    """Return the translation of a geometry_msgs/Transform as a tuple."""
    return (transform.translation.x, transform.translation.y, transform.translation.z)


def calibrate(config, shift_px=0, previous=None):
    """Run the node until every camera is calibrated; return the accepted translations.

    With `previous`, wait until every camera moved away from it, as a restored
    calibration is accepted before the moved cameras are recalibrated.
    """
    def done(rig):
        if not rig.all_in('ACCEPTED') or len(rig.accepted) < len(CAMERAS):
            return False
        return previous is None or all(
            math.dist(translation(rig.accepted[f'{name}_link']), previous[name]) > 0.02
            for name in CAMERAS)

    with calibration_node(config) as process:
        rig = CalibrationRig()
        try:
            rig.shift(shift_px)
            rig.spin_until(lambda: done(rig) or process.poll() is not None, 30.0, 'calibration')
            assert process.poll() is None, 'online_camera_calibration_node exited'
            return {name: translation(rig.accepted[f'{name}_link']) for name in CAMERAS}
        finally:
            rig.close()


def test_calibrations_are_stored_and_restored(tmp_path):
    store = tmp_path / 'store'
    config = rig_config(SHARE, tmp_path, persistence={
        'enabled': True, 'output_directory': str(store), 'history_limit': 1})
    first = calibrate(config)
    assert sorted(path.name for path in store.iterdir()) == sorted(
        f'{name}_revision_1.yaml' for name in CAMERAS)
    moved = calibrate(config, shift_px=32, previous=first)
    # The moved cameras are new revisions; history_limit keeps only the newest one.
    assert sorted(path.name for path in store.iterdir()) == sorted(
        f'{name}_revision_2.yaml' for name in CAMERAS)
    revision = yaml.safe_load((store / 'front_yn_revision_2.yaml').read_text())
    assert revision['base_frame'] == BASE_FRAME and revision['camera_frame'] == 'front_yn_link'
    assert revision['accepted_tag_id'] == CAMERAS['front_yn']
    invalid = dict(revision, base_frame='another_frame')
    (store / 'front_yn_revision_3.yaml').write_text(yaml.safe_dump(invalid))

    with calibration_node(config) as process:
        rig = CalibrationRig()
        rig.publishing = False
        try:
            rig.spin_until(lambda: len(rig.accepted) == len(CAMERAS), 10.0, 'restored transforms')
            for name in CAMERAS:
                restored = translation(rig.accepted[f'{name}_link'])
                assert math.dist(restored, moved[name]) < 1e-6
            rig.spin_until(lambda: len(rig.status) == len(CAMERAS), 5.0, 'status')
            for name in CAMERAS:
                values = rig.status[name]['values']
                assert values['mode'] == 'monitoring'
                assert values['accepted_tag_id'] == str(CAMERAS[name])
                assert values['persistence_revision'] == '2'
        finally:
            rig.close()
    assert 'ignored invalid calibration file' in process.log
    assert 'front_yn_revision_3' in process.log
