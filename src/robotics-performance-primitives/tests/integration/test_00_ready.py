# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""The stack is up: every stream, check and runtime the other tests rely on."""

import json
import time

import numpy as np
import pytest

from harness.metrics import rate_stats

pytestmark = pytest.mark.live

EXPECTED_NODES = ('/panda_umi_arm_peg', '/manipulation_coordinator', '/mode_orchestrator',
                  '/online_camera_calibration')
VLA_NODE = '/pi05_leader_runtime'  # services live under /fr3_vla_pi05_leader


def test_stack_is_ready(session, evidence, report_dir, pytestconfig):
    limits = session.limits['ready']
    nodes = session.ros.node_names()
    for node in EXPECTED_NODES + ((VLA_NODE,) if session.has_vla else ()):
        evidence.check(f'node {node}', node in nodes, node in nodes, 'present')

    cameras = session.plans['cameras']
    recorders = {name: session.record_camera_color(name, maxlen=2000)
                 for name in cameras['poles'] + [cameras['wrist']]}
    start = time.monotonic()
    time.sleep(5.0)
    for name, recorder in recorders.items():
        rate = rate_stats(recorder.stamps(start))['mean_hz']
        evidence.at_least(f'camera {name} rate', rate, limits['camera_rate_min_hz'])

    accepted = session.ros.wait_for(
        lambda: all(s == 'ACCEPTED' for s in session.cameras_accepted().values()),
        limits['timeout_s'])
    evidence.check('pole cameras accepted', bool(accepted), session.cameras_accepted(),
                   'ACCEPTED')
    evidence.at_least('ESDF products in 5 s', len(session.esdf.arrivals(start)), 1)
    evidence.check('semantic tracks', session.tracks.count > 0, session.tracks.count, '> 0')
    state, status = session.coordinator.state()
    evidence.check('coordinator ready', state == 'IDLE', state, 'IDLE', details=status)
    vla = {}
    if session.has_vla:
        vla = session.vla.wait_state(('idle', 'fault'), limits['vla_ready_timeout_s'])
        evidence.check('VLA model loaded and idle', vla.get('state') == 'idle',
                       vla.get('state'), 'idle', details=vla.get('event'))
    # The factor is averaged over a window, not read once: the simulator's status is one
    # sample of a moving rate. It warns below warn_below and never fails readiness; a
    # slow simulator needs a stronger PC, not a failed stack.
    window = limits['real_time_factor_window_s']
    start = time.monotonic()
    time.sleep(window)
    factors = [float(m.real_time_factor) for _, m in session.sim_status.since(start)]
    factor = float(np.mean(factors)) if factors else float('nan')
    evidence.note('simulator real-time factor window', {'window_s': window,
                                                        'samples': len(factors)})
    evidence.advisory(
        'simulator real-time factor', factor >= limits['real_time_factor_warn_below'],
        factor, f">= {limits['real_time_factor_warn_below']} (else warn)",
        reason=(f"simulator real-time factor fell below "
                f"{limits['real_time_factor_warn_below']} advisory target"),
        details={'window_s': window, 'samples': len(factors)},
    )
    peg = session.peg.latest() or {}
    evidence.check('PEG active', peg.get('active') == 'true', peg.get('active'), 'true')
    evidence.check('PEG publishes its statistics', 'solve_ms_p99' in peg,
                   sorted(k for k in peg if k.endswith('_p99')), 'solve_ms_p99 present')

    summary = {'target': pytestconfig.getoption('--target'),
               'camera_transport': session.camera_transport,
               'nodes': sorted(nodes),
               'cameras': session.cameras_accepted(), 'vla': vla, 'home': session.home}
    evidence.note('session', summary)
    (report_dir / 'session.json').write_text(
        json.dumps(evidence.notes['session'], indent=2, sort_keys=True), encoding='utf-8')
    assert not evidence.failures, evidence.summary()
