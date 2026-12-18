# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""The bring-up's arm controller check must not stop bring-up when the controller manager is busy."""

import subprocess
from types import SimpleNamespace

from deployment.operate import bringup

BASE = ["docker", "compose", "-f", "compose.yaml"]
ENV = {"ROS_DOMAIN_ID": "131"}
ACTIVE = (
    "arm_forward_velocity_controller     policy_execution_guardrails/VelocityShapingController  active\n"
)


def test_active_arm_controller_is_reported(monkeypatch):
    monkeypatch.setattr(bringup.subprocess, "run",
                        lambda *a, **k: SimpleNamespace(stdout=ACTIVE, returncode=0))
    assert bringup.arm_controller_active(BASE, ENV, "/panda_umi/controller_manager") is True


def test_inactive_arm_controller_is_reported_inactive(monkeypatch):
    listing = ACTIVE.replace("active", "inactive")
    monkeypatch.setattr(bringup.subprocess, "run",
                        lambda *a, **k: SimpleNamespace(stdout=listing, returncode=0))
    assert bringup.arm_controller_active(BASE, ENV, "/panda_umi/controller_manager") is False


def test_unanswered_query_counts_as_not_active(monkeypatch):
    def hang(*args, **kwargs):
        raise subprocess.TimeoutExpired(cmd=args[0], timeout=kwargs.get("timeout", 0))

    monkeypatch.setattr(bringup.subprocess, "run", hang)
    assert bringup.arm_controller_active(BASE, ENV, "/panda_umi/controller_manager") is False


def test_query_is_bounded_inside_the_container(monkeypatch):
    seen = {}

    def capture(command, **kwargs):
        seen["command"] = command
        seen["timeout"] = kwargs["timeout"]
        return SimpleNamespace(stdout="", returncode=0)

    monkeypatch.setattr(bringup.subprocess, "run", capture)
    bringup.arm_controller_active(BASE, ENV, "/panda_umi/controller_manager")
    assert "robot-hardware" in seen["command"]
    assert "sim-scene" not in seen["command"]
    shell = seen["command"][-1]
    assert f"timeout {bringup.LIST_CONTROLLERS_TIMEOUT_S} ros2 control list_controllers" in shell
    assert seen["timeout"] > bringup.LIST_CONTROLLERS_TIMEOUT_S


def test_ensure_simulated_arm_recreates_only_robot_hardware(monkeypatch):
    recreated = []
    states = iter([False, True])

    monkeypatch.setattr(bringup.time, "sleep", lambda _s: None)
    monkeypatch.setattr(bringup, "SPAWN_WAIT_S", 1.0)
    monkeypatch.setattr(bringup, "arm_controller_active", lambda *a, **k: next(states))
    # Attempt 1: deadline=1.0, check at 0.5 (False), exit loop at 2.0 -> recreate.
    # Attempt 2: deadline=11.0, check at 10.5 (True) -> return.
    ticks = iter([0.0, 0.5, 2.0, 10.0, 10.5])
    monkeypatch.setattr(bringup.time, "monotonic", lambda: next(ticks))

    def fake_run(command, **kwargs):
        recreated.append(command)
        return SimpleNamespace(stdout="", returncode=0)

    monkeypatch.setattr(bringup.subprocess, "run", fake_run)
    bringup.ensure_simulated_arm(BASE, ENV, "/panda_umi/controller_manager", 60)
    assert len(recreated) == 1
    assert "robot-hardware" in recreated[0]
    assert "sim-scene" not in recreated[0]
