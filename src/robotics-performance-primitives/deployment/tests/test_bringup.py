# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

from pathlib import Path
import subprocess
from unittest.mock import Mock, patch

import pytest
import yaml

from deployment.operate.bringup import main, startup_stages
from deployment.render.camera_config import ConfigurationError
from deployment.render.compose import render
from deployment.operate.bringup import other_running_projects as real_other_running_projects


@pytest.fixture(autouse=True)
def no_other_sites_running(monkeypatch):
    """Execution tests stub Docker; the other-site guard is tested on its own below."""
    from deployment.operate import bringup
    monkeypatch.setattr(bringup, "other_running_projects", lambda project: set())



@pytest.fixture
def compose_file(tmp_path):
    site = Path(__file__).parents[1] / "config/site.example.yaml"
    compose, _ = render(site, tmp_path / "bundle", ["full"])
    path = tmp_path / "compose.yaml"
    path.write_text(yaml.safe_dump(compose))
    return path, compose


def test_default_order(compose_file):
    _, compose = compose_file
    order = [name for _, names in startup_stages(compose) for name in names]
    assert order.index("camera-capture") < order.index("robot-hardware")
    assert order.index("robot-hardware") < order.index("policy-cameras")
    assert order.index("online-calibration") < order.index("scene-geometry")
    assert order.index("semantic-perception") < order.index("operator-ui")
    assert order.index("operator-ui") < order.index("action-executor")
    assert order.index("scene-geometry") < order.index("constraint-control")


def test_old_ui_dependency_rejected_instead_of_ignoring_order(compose_file):
    _, compose = compose_file
    compose["services"]["operator-ui"]["depends_on"]["manipulation"] = {"condition": "service_started"}
    with pytest.raises(ConfigurationError, match="regenerate"):
        startup_stages(compose)


def test_preview_never_invokes_docker_or_preflight(compose_file):
    path, _ = compose_file
    with patch("deployment.operate.bringup.subprocess.run") as execute, \
            patch("deployment.operate.bringup.check_host") as preflight:
        assert main(["--compose", str(path)]) == 0
    execute.assert_not_called()
    preflight.assert_not_called()


def test_execution_requires_acknowledgement_and_passive_preflight(compose_file):
    path, _ = compose_file
    with patch("deployment.operate.bringup.subprocess.run") as execute:
        assert main(["--compose", str(path), "--execute"]) == 1
        execute.assert_not_called()
        with patch("deployment.operate.bringup.check_host", return_value=["live owner PID 123"]):
            assert main(["--compose", str(path), "--execute", "--confirm-exclusive-ownership"]) == 1
        execute.assert_not_called()


def test_failed_stage_never_starts_later_nodes_or_auto_stops(compose_file):
    path, _ = compose_file
    calls = []

    def execute(command, **kwargs):
        calls.append(command)
        if "robot-hardware" in command:
            raise subprocess.CalledProcessError(1, command)

    with patch("deployment.operate.bringup.check_host", return_value=[]), \
            patch("deployment.operate.bringup.subprocess.run", side_effect=execute):
        assert main(["--compose", str(path), "--execute", "--confirm-exclusive-ownership"]) == 1
    assert len(calls) == 3  # config validation, capture, failed hardware stage
    assert not any("down" in command for command in calls)
    assert "--no-deps" in calls[-1] and "--wait" in calls[-1]


def test_inactive_setup_precedes_other_services_and_never_activates(compose_file):
    path, _ = compose_file
    with patch("deployment.operate.bringup.check_host", return_value=[]), \
            patch("deployment.operate.bringup.subprocess.run") as execute:
        assert main(["--compose", str(path), "--execute", "--confirm-exclusive-ownership"]) == 0
    commands = [call.args[0] for call in execute.call_args_list]
    bootstrap = next(i for i, command in enumerate(commands) if "exec" in command)
    assert "robot-hardware" in commands[bootstrap - 1]
    assert "fr3-controllers" in commands[bootstrap + 1]
    assert commands[bootstrap + 2][-4:] == ["-T", "robot-hardware", "python3", "-"]
    assert "policy-cameras" in commands[bootstrap + 3]
    assert commands[bootstrap][-2:] == [
        "arm_forward_velocity_controller", "/panda_umi/controller_manager",
    ]
    script = commands[bootstrap][-3]
    assert "'--inactive'" in script
    assert "--activate" not in script


def test_fr3_impedance_spawn_runs_once_after_robot_hardware_and_never_activates(compose_file):
    path, compose = compose_file
    assert compose["services"]["fr3-controllers"]["profiles"] == ["fr3-spawn"]
    with patch("deployment.operate.bringup.check_host", return_value=[]), \
            patch("deployment.operate.bringup.subprocess.run") as execute:
        assert main(["--compose", str(path), "--execute", "--confirm-exclusive-ownership"]) == 0
    commands = [call.args[0] for call in execute.call_args_list]
    spawns = [command for command in commands if "fr3-controllers" in command]
    assert len(spawns) == 1
    spawn = spawns[0]
    assert spawn[:4] == ["docker", "compose", "-f", str(path.resolve())]
    assert spawn[4:6] == ["--profile", "fr3-spawn"] and "run" in spawn and "--rm" in spawn
    assert not any("fr3-controllers" in command for command in commands if "up" in command)
    assert not any("--activate" in command for command in commands)


def test_inactive_setup_failure_blocks_later_stages(compose_file):
    path, _ = compose_file
    calls = []

    def execute(command, **kwargs):
        calls.append(command)
        if "exec" in command:
            raise subprocess.CalledProcessError(1, command)

    with patch("deployment.operate.bringup.check_host", return_value=[]), \
            patch("deployment.operate.bringup.subprocess.run", side_effect=execute):
        assert main(["--compose", str(path), "--execute", "--confirm-exclusive-ownership"]) == 1
    assert not any("policy-cameras" in command for command in calls)


def test_background_thread_demotion_runs_in_the_hardware_container_and_blocks_on_failure(
        compose_file):
    path, _ = compose_file
    calls = []

    def execute(command, **kwargs):
        calls.append((command, kwargs))
        if command[-2:] == ["python3", "-"]:
            raise subprocess.CalledProcessError(1, command)

    with patch("deployment.operate.bringup.check_host", return_value=[]), \
            patch("deployment.operate.bringup.subprocess.run", side_effect=execute):
        assert main(["--compose", str(path), "--execute", "--confirm-exclusive-ownership"]) == 1
    command, kwargs = calls[-1]
    assert command[-4:] == ["-T", "robot-hardware", "python3", "-"]
    assert "def select_background" in kwargs["input"]
    assert not any("policy-cameras" in command for command, _ in calls)


def test_old_compose_without_inactive_setup_rejected_before_execution(compose_file):
    path, compose = compose_file
    del compose["services"]["robot-hardware"]["x-rpp-inactive-controller"]
    path.write_text(yaml.safe_dump(compose))
    with patch("deployment.operate.bringup.subprocess.run") as execute:
        assert main(["--compose", str(path), "--execute", "--confirm-exclusive-ownership"]) == 1
    execute.assert_not_called()


def test_simulated_scene_starts_before_everything_else(tmp_path):
    from deployment.render.compose import render
    from deployment.render.camera_config import load_mapping
    config = load_mapping(Path(__file__).parents[1] / "config/site.example.yaml")
    config["hardware"] = "simulated"
    config["images"]["simulation"] = "rpp-simulation:0.1.0"
    path = tmp_path / "site.yaml"
    path.write_text(yaml.safe_dump(config))
    compose, _ = render(path, tmp_path / "bundle", ["full"])
    stages = startup_stages(compose)
    assert stages[0][1] == ["sim-scene"]
    assert stages[1][1] == ["robot-hardware"]
    order = [name for _, names in stages for name in names]
    assert order.count("sim-scene") == 1
    assert order.count("robot-hardware") == 1


def test_simulated_bringup_awaits_robot_hardware_without_real_inactive_setup(tmp_path):
    import json
    from deployment.render.camera_config import load_mapping
    config = load_mapping(Path(__file__).parents[1] / "config/site.sim-manipulation.example.yaml")
    site = tmp_path / "site.yaml"
    site.write_text(yaml.safe_dump(config))
    bundle = tmp_path / "bundle"
    compose, runtime = render(site, bundle, ["sim-manipulation"])
    bundle.mkdir()
    compose_path = bundle / "compose.yaml"
    compose_path.write_text(yaml.safe_dump(compose))
    (bundle / "runtime.json").write_text(json.dumps(runtime))
    with patch("deployment.operate.bringup.check_host", return_value=[]), \
            patch("deployment.operate.bringup.subprocess.run") as execute, \
            patch("deployment.operate.bringup.ensure_simulated_arm") as ensure_arm:
        assert main(["--compose", str(compose_path), "--execute",
                     "--confirm-exclusive-ownership"]) == 0
    ensure_arm.assert_called_once()
    commands = [call.args[0] for call in execute.call_args_list]
    assert not any("exec" in command for command in commands)
    assert not any("fr3-controllers" in command for command in commands)


def test_collider_feed_runs_in_stage_2b():
    from deployment.operate.bringup import STAGES
    names = [name for _, group in STAGES for name in group]
    assert names.index("env-colliders") > names.index("robot-hardware")
    assert ("2b environment collider feed", ("env-colliders",)) in STAGES


def test_controller_listing_reports_only_an_active_arm():
    from deployment.operate.bringup import controller_is_active
    listing = (
        "joint_state_broadcaster joint_state_broadcaster/JointStateBroadcaster inactive\n"
        "arm_forward_velocity_controller policy_execution_guardrails/VelocityShapingController active\n"
    )
    assert controller_is_active(listing, "arm_forward_velocity_controller")
    assert not controller_is_active(listing.replace(" active", " inactive"), "arm_forward_velocity_controller")
    assert not controller_is_active("", "arm_forward_velocity_controller")


def test_execute_refuses_while_another_site_is_running(tmp_path, capsys, monkeypatch):
    from deployment.operate import bringup
    monkeypatch.setattr(bringup, "other_running_projects", real_other_running_projects)
    compose = {"name": "rpp-sim-manipulation", "services": {"sim-scene": {"image": "rpp-simulation:0.1.0"}}}
    path = tmp_path / "compose.yaml"
    path.write_text(yaml.safe_dump(compose))
    running = Mock(returncode=0, stdout="rpp-sim-dev\nrpp-sim-manipulation\n", stderr="")
    with patch("deployment.operate.bringup.subprocess.run", return_value=running), \
            patch("deployment.operate.bringup.check_host") as host:
        code = bringup.main(["--compose", str(path), "--execute", "--confirm-exclusive-ownership"])
    assert code != 0
    host.assert_not_called()
    assert "rpp-sim-dev" in capsys.readouterr().err


def test_other_running_projects_ignores_this_site(tmp_path):
    running = Mock(returncode=0, stdout="rpp-sim-manipulation\n\n", stderr="")
    with patch("deployment.operate.bringup.subprocess.run", return_value=running):
        assert real_other_running_projects("rpp-sim-manipulation") == set()


def test_opt_in_robot_viewer_is_never_scheduled(compose_file):
    _, compose = compose_file
    compose = {**compose, "services": {**compose["services"], "robot-viewer": {"image": "rpp-ui:0.1.0"}}}
    scheduled = {name for _, names in startup_stages(compose) for name in names}
    assert "robot-viewer" not in scheduled
