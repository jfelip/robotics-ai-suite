# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import json
import re
from pathlib import Path

import pytest
import yaml

from deployment.render.camera_config import ConfigurationError, load_mapping
from deployment.render.compose import render as render_compose
from deployment.render.devcontainer import HEADER, main, render

CONFIG = Path(__file__).resolve().parents[1] / "config"


def _site(tmp_path, **changes):
    data = load_mapping(CONFIG / "site.sim-dev.example.yaml")
    for key, value in changes.items():
        if value is None:
            data.pop(key, None)
        else:
            data[key] = value
    path = tmp_path / "site" / "sim-dev.yaml"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(data, sort_keys=False))
    return path


def _document(path):
    document, warnings = render(path)
    return document, warnings


def test_example_site_renders_a_self_contained_dev_container(tmp_path, monkeypatch):
    monkeypatch.setattr("deployment.render.devcontainer._host_has_nvidia_gpu", lambda: False)
    document, warnings = _document(_site(tmp_path))
    assert warnings == []
    assert document["name"] == "rpp-sim-dev"
    # The developer image is the `dev` family: same Dockerfile and context as build_runtime.
    assert document["build"]["dockerfile"] == "../../deployment/images/dev.Dockerfile"
    assert document["build"]["context"] == "../../deployment"
    assert document["build"]["target"] == "dev"
    options = document["build"]["options"]
    assert options == ["-t", "rpp-dev:0.1.0"]
    assert "accelerator_stacks" not in document["initializeCommand"]
    assert document["build"]["args"]["USER_UID"] == "1000"
    assert document["build"]["args"]["RPP_BASE_IMAGE"] == "rpp-perception:0.1.0"
    assert document["build"]["args"]["RPP_FRANKA_IMAGE"] == "rpp-control:0.1.0"
    assert "select_dockerfile" not in document["initializeCommand"]
    for image in ("rpp-perception:0.1.0", "rpp-control:0.1.0"):
        assert f"docker image inspect {image}" in document["initializeCommand"]
    assert document["containerEnv"]["ROS_DOMAIN_ID"] == "141"
    assert document["containerEnv"]["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
    assert document["containerEnv"]["CYCLONEDDS_URI"] == "file:///etc/rpp/dds.xml"
    assert any(arg.endswith("cyclonedds.xml:/etc/rpp/dds.xml:ro") for arg in document["runArgs"])
    assert document["workspaceMount"].startswith("source=${localWorkspaceFolder},")
    assert "--gpus" not in document["runArgs"]
    assert "/home/" not in json.dumps(document)


def test_discovery_is_a_developer_choice_and_warns_when_wider(tmp_path):
    ros = {"domain_id": 141, "middleware": "rmw_cyclonedds_cpp", "discovery_range": "SUBNET"}
    document, warnings = _document(_site(tmp_path, ros=ros))
    assert document["containerEnv"]["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "SUBNET"
    assert len(warnings) == 1 and "SUBNET" in warnings[0] and "publish" in warnings[0]


def test_site_groups_and_dotfiles_are_opt_in(tmp_path, monkeypatch):
    monkeypatch.setattr("deployment.render.devcontainer._host_has_nvidia_gpu", lambda: False)
    dev = {"image": "rpp-dev:0.1.0", "dotfiles": [".vimrc"]}
    services = {"operator-ui": {"devices": ["/dev/dri/renderD128"], "groups": [992]}}
    document, _ = _document(_site(tmp_path, development=dev, services=services))
    args = document["runArgs"]
    assert "--gpus" not in args
    assert "NVIDIA_VISIBLE_DEVICES" not in document["containerEnv"]
    assert "NVIDIA_DRIVER_CAPABILITIES" not in document["containerEnv"]
    assert args[args.index("992") - 1] == "--group-add"
    assert "${localEnv:HOME}/.vimrc:${localEnv:HOME}/.vimrc" in args


def test_nvidia_host_silently_enables_gpus_in_dev_container(tmp_path, monkeypatch):
    monkeypatch.setattr("deployment.render.devcontainer._host_has_nvidia_gpu", lambda: True)
    monkeypatch.setattr("deployment.render.devcontainer._docker_has_nvidia_runtime", lambda: True)
    document, _ = _document(_site(tmp_path))
    args = document["runArgs"]
    assert args[args.index("--gpus") + 1] == "all"


def test_nvidia_host_without_docker_runtime_skips_gpus_in_dev_container(tmp_path, monkeypatch):
    monkeypatch.setattr("deployment.render.devcontainer._host_has_nvidia_gpu", lambda: True)
    monkeypatch.setattr("deployment.render.devcontainer._docker_has_nvidia_runtime", lambda: False)
    document, _ = _document(_site(tmp_path))
    assert "--gpus" not in document["runArgs"]


def test_docker_has_nvidia_runtime_queries_docker_info(monkeypatch):
    from subprocess import CompletedProcess
    from deployment.render.devcontainer import _docker_has_nvidia_runtime

    monkeypatch.setattr("deployment.render.devcontainer.shutil.which", lambda _: "/usr/bin/docker")
    monkeypatch.setattr(
        "deployment.render.devcontainer.subprocess.run",
        lambda *args, **kwargs: CompletedProcess(args[0], 0, stdout='{"nvidia": {"path": "nvidia-container-runtime"}, "runc": {"path": "runc"}}\n', stderr=""),
    )
    assert _docker_has_nvidia_runtime() is True

    monkeypatch.setattr(
        "deployment.render.devcontainer.subprocess.run",
        lambda *args, **kwargs: CompletedProcess(args[0], 0, stdout='{"runc": {"path": "runc"}}\n', stderr=""),
    )
    assert _docker_has_nvidia_runtime() is False

    monkeypatch.setattr(
        "deployment.render.devcontainer.subprocess.run",
        lambda *args, **kwargs: CompletedProcess(args[0], 1, stdout="", stderr="cannot connect"),
    )
    assert _docker_has_nvidia_runtime() is False


def test_dds_config_and_gui_are_mounted_only_when_configured(tmp_path):
    ros = {"domain_id": 141, "middleware": "rmw_cyclonedds_cpp", "discovery_range": "LOCALHOST",
           "dds_config": "../cyclonedds.xml"}
    gui = {"xauthority": "~/.Xauthority"}
    site = _site(tmp_path, ros=ros, gui=gui)
    document, _ = _document(site)
    assert document["containerEnv"]["CYCLONEDDS_URI"] == "file:///etc/rpp/dds.xml"
    assert any(arg.endswith(":/etc/rpp/dds.xml:ro") for arg in document["runArgs"])
    assert "XAUTHORITY=/tmp/.Xauthority" in document["runArgs"]
    assert any(arg.endswith(":/tmp/.Xauthority:ro") for arg in document["runArgs"])


@pytest.mark.parametrize("change", [
    {"development": {"nvidia_gpu": True}},
    {"development": {"dotfiles": ["../secrets"]}},
    {"development": {"image": "bad image"}},
    {"development": {"unknown": 1}},
    {"ros": {"domain_id": 999, "middleware": "rmw_cyclonedds_cpp", "discovery_range": "LOCALHOST"}},
    {"ros": {"domain_id": 141, "middleware": "rmw_fastrtps_cpp", "discovery_range": "LOCALHOST"}},
    {"user": {"uid": 0}},
    {"gui": {"x11_socket": "/tmp/.X11-unix"}},
    {"schema_version": 2},
])
def test_invalid_dev_site_is_rejected(tmp_path, change):
    with pytest.raises(ConfigurationError):
        _document(_site(tmp_path, **change))


def test_main_writes_the_project_folder_under_the_output_root(tmp_path, capsys):
    site = _site(tmp_path)
    assert main(["--site", str(site), "--output-root", str(tmp_path / "ws")]) == 0
    target = tmp_path / "ws" / ".devcontainer" / "rpp-sim-dev" / "devcontainer.json"
    text = target.read_text()
    assert text.startswith(HEADER)
    assert json.loads(text[len(HEADER):])["name"] == "rpp-sim-dev"


def test_main_reports_invalid_sites_without_writing(tmp_path, capsys):
    site = _site(tmp_path, development=None)
    assert main(["--site", str(site), "--output-root", str(tmp_path / "ws")]) == 2
    assert not (tmp_path / "ws").exists()
    assert "development section is required" in capsys.readouterr().err


def test_release_render_ignores_the_development_section(tmp_path):
    release = load_mapping(CONFIG / "site.sim-manipulation.example.yaml")
    plain = tmp_path / "plain.yaml"
    plain.write_text(yaml.safe_dump(release))
    with_dev = tmp_path / "with-dev.yaml"
    with_dev.write_text(yaml.safe_dump({**release, "development": {"dotfiles": [".vimrc"]}}))
    output = tmp_path / "bundle"
    compose_a, runtime_a = render_compose(plain, output, ["simulation"])
    compose_b, runtime_b = render_compose(with_dev, output, ["simulation"])
    assert yaml.safe_dump(compose_a) == yaml.safe_dump(compose_b)
    assert json.dumps(runtime_a, sort_keys=True) == json.dumps(runtime_b, sort_keys=True)


def test_generated_config_only_calls_scripts_that_are_tracked(tmp_path):
    root = Path(__file__).parents[2]
    document, _ = _document(_site(tmp_path))
    for key in ("initializeCommand", "postStartCommand"):
        for script in re.findall(r"(?:bash )(scripts/[\w./-]+\.sh)", document[key]):
            assert (root / script).is_file(), script
    assert (root / "scripts/recipes/libfranka.docker.sh").is_file()
    assert not (root / ".devcontainer/recipes").exists()


def test_docker_socket_is_off_by_default(tmp_path):
    document, warnings = _document(_site(tmp_path))
    assert not any("docker.sock" in arg for arg in document["runArgs"])
    assert document["workspaceFolder"] == "${localEnv:HOME}/rpp-ws/src"
    assert not any("docker_socket" in message for message in warnings)


def test_docker_socket_mounts_the_host_daemon_and_the_workspace_at_its_host_path(tmp_path):
    dev = {"image": "rpp-dev:0.1.0", "docker_socket": True}
    document, warnings = _document(_site(tmp_path, development=dev))
    assert "/var/run/docker.sock:/var/run/docker.sock" in document["runArgs"]
    assert document["workspaceFolder"] == "${localWorkspaceFolder}"
    assert document["workspaceMount"] == "source=${localWorkspaceFolder},target=${localWorkspaceFolder}/,type=bind"
    assert any("root" in message and "docker_socket" in message for message in warnings)


def test_docker_socket_must_be_a_boolean(tmp_path):
    with pytest.raises(ConfigurationError):
        _document(_site(tmp_path, development={"docker_socket": "yes"}))


def test_build_install_and_log_trees_are_named_volumes(tmp_path):
    document, _ = _document(_site(tmp_path))
    for tree in ("build", "install", "log"):
        assert f"rpp-sim-dev-{tree}:${{localEnv:HOME}}/rpp-ws/{tree}" in document["runArgs"]


def test_rpp_workspace_points_at_the_mounted_checkout(tmp_path):
    document, _ = _document(_site(tmp_path))
    assert document["containerEnv"]["RPP_WORKSPACE"] == "${localEnv:HOME}/rpp-ws/src"
    socket_document, _ = _document(_site(tmp_path, development={"docker_socket": True}))
    assert socket_document["containerEnv"]["RPP_WORKSPACE"] == "${localWorkspaceFolder}"
