# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import json
import os

import pytest

from deployment.operate import background_threads
from deployment.operate.background_threads import (
    DemotionError,
    configured_control_rate,
    realtime_threads,
    select_background,
)

LOOP = (150, 99, 1000.0)
PUBLISHER = (280, 30, 1000.0)


def test_only_peers_of_the_control_loop_are_selected():
    workers = [(tid, 99, 5.0) for tid in (163, 182, 183)]
    assert select_background([*workers, PUBLISHER, LOOP]) == (150, [163, 182, 183])


def test_a_lone_control_loop_leaves_nothing_to_demote():
    assert select_background([LOOP, PUBLISHER]) == (150, [])
    assert select_background([]) == (None, [])


@pytest.mark.parametrize("threads", [
    [(150, 99, 40.0), (163, 99, 5.0)],        # nothing runs at the control rate
    [(150, 99, 200.0), (163, 99, 5.0)],       # below the configured 1 kHz control rate
    [LOOP, (163, 99, 700.0)],                 # a second thread is nearly as busy
    [LOOP, (163, 99, 980.0)],                 # two threads match the control rate
    [LOOP, (163, 99, 2500.0)],                # a busier peer must never demote the loop
])
def test_an_unclear_control_loop_is_refused(threads):
    with pytest.raises(DemotionError, match="Cannot (confirm|tell) the"):
        select_background(threads)


def test_select_background_honors_custom_control_rate():
    assert select_background([(150, 99, 250.0), (163, 99, 5.0)], control_rate_hz=250.0) == (
        150, [163],
    )


def test_configured_control_rate_reads_controllers_yaml(tmp_path, monkeypatch):
    controllers = tmp_path / "controllers.yaml"
    controllers.write_text(
        "/**:\n  controller_manager:\n    ros__parameters:\n      update_rate: 250\n"
    )
    runtime = tmp_path / "runtime.json"
    runtime.write_text(json.dumps({
        "services": {
            "robot-hardware": {
                "argv": ["ros2", "launch", f"controllers_yaml:={controllers}"],
            },
        },
    }))
    monkeypatch.setattr(background_threads, "RUNTIME_CONFIG", runtime)
    assert configured_control_rate() == 250.0


@pytest.fixture
def fake_process(tmp_path, monkeypatch):
    """A controller manager with a control loop, two inherited workers and a publisher."""
    policies = {150: (os.SCHED_FIFO, 99), 163: (os.SCHED_FIFO, 99), 182: (os.SCHED_FIFO, 99),
                280: (os.SCHED_FIFO, 30), 119: (os.SCHED_OTHER, 0)}
    rates = {150: 1000, 163: 4, 182: 6, 280: 1000, 119: 50}
    clock = [100.0]
    process = tmp_path / "4242"
    for tid in policies:
        (process / "task" / str(tid)).mkdir(parents=True)
        (process / "task" / str(tid) / "schedstat").write_text("0 0 0\n")
    (process / "comm").write_text("ros2_control_no\n")
    (tmp_path / "self").mkdir()

    def advance(seconds):
        clock[0] += seconds
        for tid, rate in rates.items():
            (process / "task" / str(tid) / "schedstat").write_text(f"0 0 {int(rate * seconds)}\n")

    def set_policy(tid, policy, param):
        policies[tid] = (policy, param.sched_priority)

    monkeypatch.setattr(background_threads, "PROC", tmp_path)
    monkeypatch.setattr(background_threads, "RUNTIME_CONFIG", tmp_path / "missing-runtime.json")
    monkeypatch.setattr(background_threads.time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(background_threads.time, "sleep", advance)
    monkeypatch.setattr(background_threads.os, "sched_getscheduler", lambda tid: policies[tid][0])
    monkeypatch.setattr(background_threads.os, "sched_getparam",
                        lambda tid: os.sched_param(policies[tid][1]))
    monkeypatch.setattr(background_threads.os, "sched_setscheduler", set_policy)
    return policies


def test_main_demotes_inherited_workers_and_keeps_the_loop_and_publisher(fake_process, capsys):
    assert background_threads.main([]) == 0
    assert fake_process[163] == fake_process[182] == (os.SCHED_OTHER, 0)
    assert fake_process[150] == (os.SCHED_FIFO, 99)
    assert fake_process[280] == (os.SCHED_FIFO, 30)
    assert "demoted 2 background threads" in capsys.readouterr().out
    assert background_threads.main([]) == 0  # nothing left to demote on a second run


def test_delayed_sampling_uses_actual_elapsed_monotonic_time(fake_process, tmp_path, monkeypatch):
    clock = [50.0]
    process = tmp_path / "4242"
    # Over a 5-second delayed sleep, a 40 Hz thread accumulates 200 runs.
    delayed_runs = {150: 200, 163: 25, 182: 25, 280: 5000}

    def delayed_sleep(_seconds):
        clock[0] += 5.0
        for tid, delta in delayed_runs.items():
            stat = process / "task" / str(tid) / "schedstat"
            current = int(stat.read_text().split()[2])
            stat.write_text(f"0 0 {current + delta}\n")

    monkeypatch.setattr(background_threads.time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(background_threads.time, "sleep", delayed_sleep)
    sampled = dict((tid, rate) for tid, _, rate in realtime_threads(4242))
    assert sampled[150] == pytest.approx(40.0)
    before = dict(fake_process)
    assert background_threads.main(["--control-rate", "200"]) == 1
    assert fake_process == before


def test_main_fails_without_changes_when_the_process_is_missing(fake_process, tmp_path, capsys):
    (tmp_path / "4242" / "comm").write_text("something_else\n")
    before = dict(fake_process)
    assert background_threads.main([]) == 1
    assert fake_process == before
    assert "Expected one ros2_control_no process" in capsys.readouterr().err
