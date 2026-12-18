# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""A dirty session stops the run with the restart code, after the test is recorded."""

import json
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest
from _pytest.outcomes import Exit

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import conftest  # noqa: E402


@pytest.fixture
def live_report(tmp_path, monkeypatch):
    monkeypatch.setitem(conftest._RUN, 'report', tmp_path)
    monkeypatch.setitem(conftest._RUN, 'outcomes', {})
    return tmp_path


def test_a_finished_test_is_recorded(live_report):
    conftest.pytest_runtest_logfinish('test_a.py::test_one', ('test_a.py', 1, 'test_one'))
    assert (live_report / conftest.RAN_RECORD).read_text().split() == ['test_a.py::test_one']


def test_a_clean_session_keeps_running(live_report):
    conftest.pytest_runtest_logfinish('test_a.py::test_two', ('test_a.py', 2, 'test_two'))


def test_a_dirty_session_stops_the_run_with_the_restart_code(live_report):
    (live_report / conftest.DIRTY_MARKER).write_text('cleanup failed', encoding='utf-8')
    with pytest.raises(Exit) as stopped:
        conftest.pytest_runtest_logfinish('test_a.py::test_dirty', ('test_a.py', 3, 'test_dirty'))
    assert stopped.value.returncode == conftest.RESTART_EXIT
    assert 'test_a.py::test_dirty' in (live_report / conftest.RAN_RECORD).read_text()


def test_the_restart_code_matches_the_runner():
    runner = (ROOT.parents[1] / 'scripts' / 'rpp_integration_tests.py').read_text()
    assert f'RESTART_EXIT = {conftest.RESTART_EXIT}' in runner


def _read_phases(report: Path) -> list[dict]:
    return [
        json.loads(line)
        for line in (report / conftest.PHASES_RECORD).read_text(encoding='utf-8').splitlines()
    ]


@pytest.mark.parametrize('reports,expected_outcome', [
    ([('setup', 'passed'), ('call', 'passed'), ('teardown', 'passed')], 'passed'),
    ([('setup', 'skipped'), ('teardown', 'passed')], 'skipped'),
    ([('setup', 'failed'), ('teardown', 'passed')], 'failed'),
    ([('setup', 'passed'), ('call', 'passed'), ('teardown', 'failed')], 'teardown_failed'),
])
def test_phase_hooks_record_paired_events_and_outcomes(live_report, reports, expected_outcome):
    nodeid = f'test_a.py::test_{expected_outcome}'
    loc = ('test_a.py', 10, f'test_{expected_outcome}')
    conftest.pytest_runtest_logstart(nodeid, loc)
    for when, outcome in reports:
        conftest.pytest_runtest_logreport(
            SimpleNamespace(nodeid=nodeid, when=when, outcome=outcome)
        )
    conftest.pytest_runtest_logfinish(nodeid, loc)

    records = _read_phases(live_report)
    assert [r['event'] for r in records] == ['start', 'end']
    assert all(r['nodeid'] == nodeid for r in records)
    assert records[1]['outcome'] == expected_outcome
    assert (live_report / conftest.RAN_RECORD).read_text().split() == [nodeid]


def test_dirty_session_records_phase_end_before_restart(live_report):
    nodeid = 'test_a.py::test_dirty_phase'
    loc = ('test_a.py', 20, 'test_dirty_phase')
    conftest.pytest_runtest_logstart(nodeid, loc)
    conftest.pytest_runtest_logreport(
        SimpleNamespace(nodeid=nodeid, when='call', outcome='failed')
    )
    (live_report / conftest.DIRTY_MARKER).write_text('cleanup failed', encoding='utf-8')
    with pytest.raises(Exit) as stopped:
        conftest.pytest_runtest_logfinish(nodeid, loc)
    assert stopped.value.returncode == conftest.RESTART_EXIT
    records = _read_phases(live_report)
    assert [(r['event'], r.get('outcome')) for r in records] == [('start', None), ('end', 'failed')]
