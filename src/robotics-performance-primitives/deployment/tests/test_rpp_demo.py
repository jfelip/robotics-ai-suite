# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Tests for the Docker simulated demo runner scripts/rpp_demo.py."""

import importlib.util
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]


@pytest.fixture(scope="module")
def rpp_demo():
    spec = importlib.util.spec_from_file_location("rpp_demo", REPO / "scripts" / "rpp_demo.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def test_resolve_compose_file_by_site_name(rpp_demo, tmp_path):
    expected = (tmp_path / "sites" / "sim-manipulation" / "rendered" / "compose.yaml").resolve()
    assert rpp_demo.resolve_compose_file(tmp_path, "sim-manipulation") == expected


def test_resolve_compose_file_by_directory_or_file(rpp_demo, tmp_path):
    site_dir = tmp_path / "custom-site"
    compose = site_dir / "rendered" / "compose.yaml"
    compose.parent.mkdir(parents=True)
    compose.write_text("services: {}\n", encoding="utf-8")

    assert rpp_demo.resolve_compose_file(tmp_path, str(site_dir)) == compose.resolve()
    assert rpp_demo.resolve_compose_file(tmp_path, str(compose)) == compose.resolve()


def test_build_command_actions(rpp_demo, tmp_path):
    compose = tmp_path / "compose.yaml"
    up_cmd = rpp_demo.build_command("up", compose, stage_timeout=90)
    assert up_cmd == [
        sys.executable, "-m", "deployment.operate.bringup",
        "--compose", str(compose), "--execute", "--confirm-exclusive-ownership",
        "--stage-timeout", "90",
    ]
    assert rpp_demo.build_command("preview", compose) == [
        sys.executable, "-m", "deployment.operate.bringup", "--compose", str(compose),
    ]
    assert rpp_demo.build_command("down", compose) == [
        "docker", "compose", "-f", str(compose), "down", "--remove-orphans",
    ]
    assert rpp_demo.build_command("status", compose) == [
        "docker", "compose", "-f", str(compose), "ps",
    ]


def test_main_prompts_setup_when_compose_missing(rpp_demo, tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(rpp_demo, "REPO_ROOT", tmp_path)
    assert rpp_demo.main(["up", "--site", "sim-manipulation"]) == 1
    assert "./scripts/rpp_setup.py --site sim-manipulation" in capsys.readouterr().err


def test_main_invokes_bringup_for_existing_site(rpp_demo, tmp_path, monkeypatch):
    compose = tmp_path / "sites" / "sim-manipulation" / "rendered" / "compose.yaml"
    compose.parent.mkdir(parents=True)
    compose.write_text("services: {}\n", encoding="utf-8")
    monkeypatch.setattr(rpp_demo, "REPO_ROOT", tmp_path)
    recorded = []
    def fake_run(cmd, cwd=None, check=False):
        recorded.append((cmd, cwd))
        return type("R", (), {"returncode": 0})()

    monkeypatch.setattr(rpp_demo.subprocess, "run", fake_run)

    assert rpp_demo.main(["up"]) == 0
    assert len(recorded) == 1
    cmd, cwd = recorded[0]
    assert cwd == tmp_path
    assert cmd[1:4] == ["-m", "deployment.operate.bringup", "--compose"]
    assert "--execute" in cmd
    assert "--confirm-exclusive-ownership" in cmd


def test_host_demo_runs_robot_hardware_locally_in_both_modes():
    spec = importlib.util.spec_from_file_location(
        "rpp_host_demo", REPO / "scripts" / "rpp_host_demo.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)

    assert "robot-hardware" in module.RENDERED_STAGES

    single_args = type("Args", (), {"sim_host": False, "transport": {}})()
    single_panes = [name for _, panes in module.layout_for(single_args) for name, _ in panes]
    assert "sim" in single_panes
    assert "robot-hardware" in single_panes
    assert single_panes.index("sim") < single_panes.index("robot-hardware")

    split_args = type("Args", (), {"sim_host": True, "transport": {}})()
    split_panes = [name for _, panes in module.layout_for(split_args) for name, _ in panes]
    assert "sim" not in split_panes
    assert "robot-hardware" in split_panes
    assert split_panes[0] == "robot-hardware"
