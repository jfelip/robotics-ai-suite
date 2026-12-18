# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

from pathlib import Path
import subprocess
from unittest.mock import patch

import pytest
import yaml

from deployment.render.camera_config import ConfigurationError
from deployment.render.compose import render
from deployment.operate.recover import controller_is_active, main, recovery_order


@pytest.fixture
def compose_file(tmp_path):
    site = Path(__file__).parents[1] / "config/site.example.yaml"
    compose, _ = render(site, tmp_path / "bundle", ["full"])
    path = tmp_path / "compose.yaml"
    path.write_text(yaml.safe_dump(compose))
    return path, compose


def test_default_chain_order(compose_file):
    _, compose = compose_file
    assert recovery_order(compose, False) == [
        "constraint-control", "action-executor", "mode-manager", "manipulation",
    ]


def test_hardware_is_first_when_included(compose_file):
    _, compose = compose_file
    assert recovery_order(compose, True)[:2] == ["robot-hardware", "constraint-control"]


def test_partial_deployment_restarts_only_rendered_services(tmp_path):
    site = Path(__file__).parents[1] / "config/site.example.yaml"
    compose, _ = render(site, tmp_path / "bundle", ["visualization"])
    assert recovery_order(compose, False) == []
    with pytest.raises(ConfigurationError):
        recovery_order({"services": {"operator-ui": compose["services"]["operator-ui"]}}, True)


def test_controller_state_parsing():
    output = (
        "arm_forward_velocity_controller rpp/VelocityShapingController   inactive\n"
        "joint_state_broadcaster         joint_state_broadcaster/JSB     active\n"
    )
    assert not controller_is_active(output, "arm_forward_velocity_controller")
    assert controller_is_active(output.replace("inactive", "active"), "arm_forward_velocity_controller")
    assert not controller_is_active(output, "missing_controller")


def test_preview_runs_nothing(compose_file, capsys):
    path, _ = compose_file
    with patch("subprocess.run") as run:
        assert main(["--compose", str(path), "--include-robot-hardware"]) == 0
    run.assert_not_called()
    assert "Preview only" in capsys.readouterr().out


def test_execute_requires_confirmation(compose_file):
    path, _ = compose_file
    with patch("subprocess.run") as run:
        assert main(["--compose", str(path), "--execute"]) == 1
    run.assert_not_called()


def test_execute_recreates_chain_in_order(compose_file):
    path, _ = compose_file
    ok = subprocess.CompletedProcess([], 0, "", "")
    with patch("subprocess.run", return_value=ok) as run:
        assert main(["--compose", str(path), "--execute", "--confirm-robot-stopped"]) == 0
    recreated = [call.args[0][-1] for call in run.call_args_list if "up" in call.args[0]]
    assert recreated == [
        "constraint-control", "action-executor", "mode-manager", "manipulation",
    ]
    assert all("--force-recreate" in call.args[0] and "--no-deps" in call.args[0]
               for call in run.call_args_list if "up" in call.args[0])


def test_hardware_restart_refused_while_arm_controller_active(compose_file):
    path, _ = compose_file
    active = subprocess.CompletedProcess(
        [], 0, "arm_forward_velocity_controller x/Y active\n", "")

    def fake(cmd, **_):
        return active if "exec" in cmd else subprocess.CompletedProcess([], 0, "", "")

    with patch("subprocess.run", side_effect=fake) as run:
        assert main(["--compose", str(path), "--include-robot-hardware",
                     "--execute", "--confirm-robot-stopped"]) == 1
    assert not any("up" in call.args[0] for call in run.call_args_list)


def test_hardware_restart_loads_controller_inactive(compose_file):
    path, _ = compose_file
    inactive = subprocess.CompletedProcess(
        [], 0, "arm_forward_velocity_controller x/Y inactive\n", "")
    with patch("subprocess.run", return_value=inactive) as run:
        assert main(["--compose", str(path), "--include-robot-hardware",
                     "--execute", "--confirm-robot-stopped"]) == 0
    calls = [call.args[0] for call in run.call_args_list]
    up_hw = next(i for i, c in enumerate(calls) if "up" in c and c[-1] == "robot-hardware")
    spawner = next(i for i, c in enumerate(calls) if "exec" in c and "spawner" in " ".join(c))
    up_cc = next(i for i, c in enumerate(calls) if "up" in c and c[-1] == "constraint-control")
    assert up_hw < spawner < up_cc
    assert "--inactive" in " ".join(calls[spawner])
