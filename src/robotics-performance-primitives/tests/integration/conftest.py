# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Live integration suite: run through scripts/rpp_integration_tests.py.

Without ``--live`` every live test is skipped, so a plain pytest run of the
repository stays offline. The runner brings the stack up, then runs pytest with
``--live`` against it, inside the rpp-dev image.
"""

import json
import sys
import time
import warnings
from datetime import datetime, timezone
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

from harness import config as suite_config  # noqa: E402
from harness.evidence import Evidence  # noqa: E402

# Exit code of a run that stopped because its session went dirty: the runner restarts the
# stack and runs the tests that have not run yet. Keep it equal to RESTART_EXIT in the runner.
RESTART_EXIT = 75
DIRTY_MARKER = 'dirty'
RAN_RECORD = 'ran.txt'
PHASES_RECORD = 'phases.jsonl'


def pytest_addoption(parser: pytest.Parser) -> None:
    group = parser.getgroup('rpp-integration')
    group.addoption('--live', action='store_true',
                    help='run the live tests against the running stack')
    group.addoption('--report-dir', default='log/integration/latest',
                    help='evidence JSON and session summary directory')
    group.addoption('--thresholds', default=str(suite_config.CONFIG_DIR / 'thresholds.yaml'))
    group.addoption('--scenarios', default=str(suite_config.CONFIG_DIR / 'scenarios.yaml'))
    group.addoption('--vla-attempts', type=int, default=None,
                    help='VLA attempts (default: thresholds vla.attempts)')
    group.addoption('--target', default='split', help='recorded in the session summary')
    group.addoption('--camera-transport', choices=('shm', 'image', 'compressed'), default=None,
                    help='active camera transport of the stack (default: compressed for split, '
                         'shm for compose)')


def pytest_configure(config: pytest.Config) -> None:
    config.addinivalue_line('markers', 'live: needs the running stack (--live)')


def pytest_collection_modifyitems(config: pytest.Config, items: list) -> None:
    if config.getoption('--live'):
        return
    skip = pytest.mark.skip(reason='live test: run scripts/rpp_integration_tests.py')
    for item in items:
        if 'live' in item.keywords:
            item.add_marker(skip)


@pytest.fixture(scope='session')
def suite(pytestconfig: pytest.Config) -> dict:
    """Thresholds and scenarios, checked."""
    loaded = suite_config.load(Path(pytestconfig.getoption('--thresholds')),
                               Path(pytestconfig.getoption('--scenarios')))
    attempts = pytestconfig.getoption('--vla-attempts')
    if attempts is not None:
        loaded['thresholds']['vla']['attempts'] = attempts
    return loaded


@pytest.fixture(scope='session')
def report_dir(pytestconfig: pytest.Config) -> Path:
    path = Path(pytestconfig.getoption('--report-dir'))
    path.mkdir(parents=True, exist_ok=True)
    return path


@pytest.fixture(scope='session')
def session(suite: dict, report_dir: Path, pytestconfig: pytest.Config):
    """The live session, with its baseline captured."""
    from harness.session import Session  # noqa: PLC0415 (ROS only when live)
    target = pytestconfig.getoption('--target')
    transport = pytestconfig.getoption('--camera-transport')
    if transport is None:
        transport = 'compressed' if target == 'split' else 'shm'
    live = Session(suite, report_dir, target, camera_transport=transport)
    try:
        live.capture_baseline()
        yield live
    finally:
        live.close()


@pytest.fixture
def evidence(request: pytest.FixtureRequest, report_dir: Path):
    """Checks of the test, written to the report directory afterwards."""
    record = Evidence(request.node.nodeid)
    yield record
    record.write(report_dir / 'evidence')
    for line in record.warning_lines():
        _RUN.setdefault('warnings', []).append((request.node.nodeid, line))
        warnings.warn(f'{request.node.nodeid}: {line}', UserWarning, stacklevel=1)


@pytest.fixture
def clean(session, evidence, report_dir):
    """Baseline check before the test, cleanup after it.

    A failed cleanup marks the session dirty; the tests after it fail at setup.
    """
    from harness.session import SessionDirty  # noqa: PLC0415
    if session.dirty:
        pytest.fail(f'session dirty since {session.dirty}; the runner restarts the stack')
    problems = session.baseline_problems()
    evidence.note('baseline problems', problems)
    if problems:
        pytest.fail('not at baseline: ' + '; '.join(problems))
    yield session
    try:
        evidence.note('cleanup', session.cleanup())
    except (SessionDirty, RuntimeError, TimeoutError) as error:
        session.dirty = f'{evidence.test}: {error}'
        evidence.note('cleanup failure', str(error))
        (report_dir / DIRTY_MARKER).write_text(session.dirty, encoding='utf-8')
        raise


_RUN = {}


def pytest_sessionstart(session: pytest.Session) -> None:
    """Live runs only: the report directory belongs to the runner."""
    _RUN['warnings'] = []
    if not session.config.getoption('--live'):
        return
    report = Path(session.config.getoption('--report-dir'))
    report.mkdir(parents=True, exist_ok=True)
    (report / DIRTY_MARKER).unlink(missing_ok=True)
    _RUN['report'] = report


def pytest_terminal_summary(terminalreporter, exitstatus: int, config: pytest.Config) -> None:
    """Print every recorded threshold warning explicitly with its reason."""
    recorded = _RUN.get('warnings') or []
    if not recorded:
        return
    terminalreporter.write_sep('=', 'RPP threshold warnings', yellow=True)
    by_test = {}
    for nodeid, line in recorded:
        by_test.setdefault(nodeid, []).append(line)
    for nodeid, lines in by_test.items():
        terminalreporter.write_line(f'{nodeid}:')
        for line in lines:
            terminalreporter.write_line(f'  WARNING {line}')


def _write_phase_event(report: Path, event: str, nodeid: str, **extra) -> None:
    record = {
        'event': event,
        'nodeid': nodeid,
        'epoch_s': round(time.time(), 6),
        'utc': datetime.now(timezone.utc).isoformat(),
        **extra,
    }
    with (report / PHASES_RECORD).open('a', encoding='utf-8') as handle:
        handle.write(json.dumps(record) + '\n')


def pytest_runtest_logstart(nodeid: str, location: tuple) -> None:
    report = _RUN.get('report')
    if report is None:
        return
    _RUN.setdefault('outcomes', {})[nodeid] = 'running'
    _write_phase_event(report, 'start', nodeid)


def pytest_runtest_logreport(report: pytest.TestReport) -> None:
    report_dir = _RUN.get('report')
    if report_dir is None:
        return
    if report.when == 'call' or (report.when == 'setup' and report.outcome != 'passed'):
        _RUN.setdefault('outcomes', {})[report.nodeid] = report.outcome
    elif report.when == 'teardown' and report.outcome == 'failed':
        _RUN.setdefault('outcomes', {})[report.nodeid] = 'teardown_failed'


def pytest_runtest_logfinish(nodeid: str, location: tuple) -> None:
    """Record each finished test; stop the run when its cleanup left the session dirty."""
    report = _RUN.get('report')
    if report is None:
        return
    outcome = _RUN.get('outcomes', {}).get(nodeid, 'unknown')
    _write_phase_event(report, 'end', nodeid, outcome=outcome)
    with (report / RAN_RECORD).open('a', encoding='utf-8') as handle:
        handle.write(nodeid + '\n')
    if (report / DIRTY_MARKER).exists():
        pytest.exit('session dirty: stopping so the runner restarts the stack',
                    returncode=RESTART_EXIT)
