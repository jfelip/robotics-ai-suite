# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Acceptance tests of the online camera calibration node against synthetic cameras.

One node runs for the module; the tests share it and run in order: calibration,
monitoring, tag loss, processing toggle, recalibration after a camera move and a
stopped stream. Each test leaves the cameras publishing their tags.
"""

import math

from online_camera_calibration_rig import (
    CAMERAS, calibration_node, CalibrationRig, require_online_camera_calibration, rig_config,
)

SHARE = require_online_camera_calibration()

import pytest  # noqa: E402
from std_srvs.srv import SetBool  # noqa: E402


def translation(transform):
    """Return the translation of a geometry_msgs/Transform as a tuple."""
    return (transform.translation.x, transform.translation.y, transform.translation.z)


@pytest.fixture(scope='module')
def rig(tmp_path_factory):
    """Start the node and the synthetic cameras and wait for every camera to calibrate."""
    config = rig_config(
        SHARE, tmp_path_factory.mktemp('calibration'),
        monitoring_policy={'drift_check_count': 2})
    with calibration_node(config) as process:
        rig = CalibrationRig()
        rig.watch_overlays()
        try:
            rig.spin_until(lambda: rig.all_in('ACCEPTED') or process.poll() is not None, 30.0,
                           'initial calibration')
            assert process.poll() is None, 'online_camera_calibration_node exited'
            yield rig
        finally:
            rig.close()


def test_every_camera_is_calibrated_and_published(rig):
    rig.spin_until(lambda: all(f'{name}_link' in rig.accepted for name in CAMERAS), 5.0,
                   'accepted transforms')
    for name, tag in CAMERAS.items():
        values = rig.status[name]['values']
        assert values['mode'] == 'monitoring'
        assert values['accepted_tag_id'] == str(tag)
        assert values['processing_enabled'] == 'true'
        assert rig.status[name]['level'] == 0
    rig.spin_until(lambda: len(rig.overlays) == len(CAMERAS), 5.0, 'debug overlays')
    overlay = rig.overlays['front_yn']
    assert (overlay.encoding, overlay.width, overlay.height) == ('bgr8', 1280, 960)
    assert rig.markers == {0, 1, 2}
    assert rig.observations > 0


def test_monitoring_checks_each_camera_at_the_monitoring_rate(rig):
    observations, statuses = rig.observations, rig.status_messages
    rig.spin_for(4.0)
    # One check per camera per second; while calibrating it would be 20 per second.
    assert (rig.observations - observations) / 4.0 <= 1.5 * len(CAMERAS)
    assert (rig.status_messages - statuses) / 4.0 <= 2.0
    assert all(rig.status[name]['values']['mode'] == 'monitoring' for name in CAMERAS)


def test_lost_tags_keep_the_accepted_calibration(rig):
    accepted, messages = dict(rig.accepted), rig.accepted_messages
    rig.tags_visible = False
    try:
        rig.spin_for(3.5)
        assert rig.accepted_messages == messages
        assert rig.accepted == accepted
        assert rig.all_in('ACCEPTED')
        assert all(rig.status[name]['values']['mode'] == 'monitoring' for name in CAMERAS)
    finally:
        rig.tags_visible = True


def test_disabled_processing_keeps_the_accepted_calibration(rig):
    client = rig.node.create_client(SetBool, '/online_camera_calibration/set_enabled')
    assert client.wait_for_service(timeout_sec=5.0)

    def call(enabled):
        future = client.call_async(SetBool.Request(data=enabled))
        rig.spin_until(future.done, 5.0, 'set_enabled')
        return future.result()

    response = call(False)
    assert response.success and 'accepted static transforms retained' in response.message
    rig.spin_until(lambda: rig.all_in('DISABLED'), 3.0, 'disabled status')
    observations = rig.observations
    rig.spin_for(1.5)
    assert rig.observations == observations
    assert all(rig.status[name]['values']['processing_enabled'] == 'false' for name in CAMERAS)
    assert 'already' in call(False).message
    response = call(True)
    assert response.success and response.message.endswith('enabled')
    rig.spin_until(lambda: rig.all_in('ACCEPTED'), 5.0, 'processing resumed')


def test_moved_cameras_are_recalibrated(rig):
    before = {name: translation(rig.accepted[f'{name}_link']) for name in CAMERAS}
    rig.shift(32)

    def moved():
        return all(math.dist(translation(rig.accepted[f'{name}_link']), before[name]) > 0.02
                   for name in CAMERAS)
    rig.spin_until(moved, 20.0, 'recalibration')
    rig.spin_until(lambda: all(rig.status[name]['values']['mode'] == 'monitoring'
                               for name in CAMERAS), 5.0, 'monitoring after recalibration')
    assert rig.all_in('ACCEPTED')


def test_stopped_stream_is_reported_stale(rig):
    accepted = dict(rig.accepted)
    rig.publishing = False
    try:
        rig.spin_until(lambda: rig.all_in('IMAGE_STREAM_STALE'), 5.0, 'stale streams')
        assert rig.accepted == accepted
        assert all('accepted_tag_id' in rig.status[name]['values'] for name in CAMERAS)
    finally:
        rig.publishing = True
    rig.spin_until(lambda: rig.all_in('ACCEPTED'), 5.0, 'stream recovery')
