# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""RViz config transport rewriting for scripts/rpp_integration_tests.py."""

import importlib.util
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
RUNNER_PATH = REPO_ROOT / "scripts" / "rpp_integration_tests.py"
INTEGRATION_RVIZ = REPO_ROOT / "tests" / "integration" / "rviz" / "integration.rviz"


def _load_runner():
    spec = importlib.util.spec_from_file_location("rpp_integration_tests", RUNNER_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _image_displays(config: dict) -> list[dict]:
    found: list[dict] = []

    def walk(displays: list[dict]) -> None:
        for display in displays:
            if isinstance(display.get("Displays"), list):
                walk(display["Displays"])
            if display.get("Class") == "rviz_default_plugins/Image":
                found.append(display)

    walk(config["Visualization Manager"]["Displays"])
    return found


def test_compressed_transport_appends_compressed_suffix(tmp_path: Path) -> None:
    runner = _load_runner()
    rendered = runner.render_rviz_config(
        INTEGRATION_RVIZ, "compressed", tmp_path / "integration.rviz"
    )
    config = yaml.safe_load(rendered.read_text(encoding="utf-8"))
    images = _image_displays(config)
    assert len(images) == 5
    for display in images:
        assert display["Topic"]["Value"].endswith("/color/image_raw/compressed")
        assert "Transport Hint" not in display
        assert "Transport Hint" not in display["Topic"]


def test_shm_and_image_transports_keep_raw_topic(tmp_path: Path) -> None:
    runner = _load_runner()
    for mode in ("shm", "image"):
        rendered = runner.render_rviz_config(
            INTEGRATION_RVIZ, mode, tmp_path / f"{mode}.rviz"
        )
        config = yaml.safe_load(rendered.read_text(encoding="utf-8"))
        images = _image_displays(config)
        assert len(images) == 5
        for display in images:
            assert display["Topic"]["Value"].endswith("/color/image_raw")
            assert "Transport Hint" not in display
            assert "Transport Hint" not in display["Topic"]


def test_compressed_rewrite_is_idempotent(tmp_path: Path) -> None:
    runner = _load_runner()
    first = runner.render_rviz_config(INTEGRATION_RVIZ, "compressed", tmp_path / "first.rviz")
    second = runner.render_rviz_config(first, "compressed", tmp_path / "second.rviz")
    config = yaml.safe_load(second.read_text(encoding="utf-8"))
    for display in _image_displays(config):
        assert display["Topic"]["Value"].endswith("/color/image_raw/compressed")
        assert not display["Topic"]["Value"].endswith("/compressed/compressed")


def test_parse_args_accepts_custom_rviz_config(tmp_path: Path) -> None:
    runner = _load_runner()
    custom = tmp_path / "custom.rviz"
    custom.write_text("{}", encoding="utf-8")
    args = runner.parse_args(["--rviz", "--rviz-config", str(custom)])
    assert args.rviz is True
    assert args.rviz_config == custom.resolve()


def test_split_main_requires_peer_and_vla_model(monkeypatch, capsys) -> None:
    monkeypatch.delenv("RPP_DEMO_HOST", raising=False)
    monkeypatch.delenv("RPP_VLA_MODEL", raising=False)
    runner = _load_runner()
    assert runner.main(["--target", "split"]) == 2
    assert "--peer" in capsys.readouterr().err
    assert runner.main(["--target", "split", "--peer", "192.0.2.10", "--ssh-user", "tester"]) == 2
    assert "--vla-model" in capsys.readouterr().err


def test_split_forwards_remote_workspace_to_host_demo(monkeypatch) -> None:
    runner = _load_runner()
    ssh_commands: list[str] = []
    monkeypatch.setattr(runner, "run", lambda *a, **kw: None)
    monkeypatch.setattr(runner, "wait_remote_ready", lambda *a, **kw: None)
    monkeypatch.setattr(
        runner, "remote_host_demo_script",
        lambda args: "src/robotics-performance-primitives/scripts/rpp_host_demo.py",
    )
    monkeypatch.setattr(runner, "ssh", lambda args, cmd, **kw: ssh_commands.append(cmd))

    args = runner.parse_args([
        "--target", "split",
        "--peer", "192.0.2.10",
        "--ssh-user", "tester",
        "--remote-workspace", "~/custom-ws",
        "--vla-model", "/models/pi05",
    ])
    runner.bring_up_split(args)
    assert len(ssh_commands) == 1
    assert "--workspace" in ssh_commands[0]
    assert "--site" in ssh_commands[0]
    assert "~/custom-ws/site" in ssh_commands[0]

    ssh_commands.clear()
    monkeypatch.setattr(
        runner, "run",
        lambda *a, **kw: type("R", (), {"stdout": ""})(),
    )
    monkeypatch.setattr(
        runner, "ssh",
        lambda args, cmd, **kw: (ssh_commands.append(cmd), type("R", (), {"stdout": ""})())[1],
    )
    runner.tear_down(args)
    assert any("down --workspace" in cmd and "~/custom-ws" in cmd for cmd in ssh_commands)
