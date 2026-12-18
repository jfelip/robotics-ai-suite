# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""The ESDF and TSDF fields keep up with their cameras up to their configured rate.

A field cannot be produced faster than the cameras deliver images, so the rate
each field must reach is its configured rate, capped by the slowest pole camera.
"""

import time

import pytest

from harness.metrics import rate_stats
from harness.peg import number

pytestmark = pytest.mark.live

REJECTIONS = ('esdf_products_rejected_for_mask', 'esdf_products_rejected_for_stale',
              'esdf_products_rejected_for_validation')


def test_fields_stream_at_their_rate(clean, evidence):
    session = clean
    limits = session.limits['esdf_rate']
    cameras = session.plans['cameras']
    recorders = {name: session.record_camera_color(name, maxlen=5000)
                 for name in cameras['poles']}
    before = session.peg.latest() or {}
    start = time.monotonic()
    time.sleep(limits['window_s'])
    end = time.monotonic()
    camera_hz = {name: rate_stats(r.stamps(start, end))['mean_hz'] for name, r in recorders.items()}
    expected = min([limits['configured_hz']] + list(camera_hz.values()))
    evidence.note('pole camera rates', camera_hz)
    evidence.at_least('slowest pole camera rate', min(camera_hz.values()),
                      session.limits['ready']['camera_rate_min_hz'], details=camera_hz)
    minimum = expected * limits['min_fraction']
    esdf = rate_stats(session.esdf.arrivals(start, end))
    tsdf = rate_stats(session.tsdf_arrivals.stamps(start, end))
    evidence.at_least('ESDF rate', esdf['mean_hz'], minimum, details=esdf)
    evidence.at_most('ESDF interval p99', esdf['interval_p99'], limits['max_interval_p99_s'])
    evidence.at_least('TSDF rate', tsdf['mean_hz'], minimum, details=tsdf)

    windows = [v for _, v in session.peg.diagnostics.since(start, end) if v]
    peg_rates = [number(v, 'esdf_freq_hz_mean') for v in windows]
    peg_rate = min(peg_rates) if peg_rates else float('nan')
    evidence.at_least('PEG ESDF rate', peg_rate, esdf['mean_hz'] * limits['peg_rate_min_fraction'])
    after = windows[-1] if windows else {}
    for key in REJECTIONS:
        grown = number(after, key, 0.0) - number(before, key, 0.0)
        evidence.at_most(f'PEG {key} during the window', grown, 0.0)
    evidence.check('PEG accepts ESDF products', after.get('esdf_enabled') == 'true',
                   after.get('esdf_enabled'), 'true',
                   details={'accepted': after.get('esdf_products_accepted')})
    assert not evidence.failures, evidence.summary()
