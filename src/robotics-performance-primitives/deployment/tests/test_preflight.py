# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import os
from unittest.mock import Mock, patch

import pytest

from deployment.operate.preflight import check_host, intel_vpu_loaded, online_host_cpus


def test_missing_mount_and_image_are_explicit_errors(tmp_path):
    compose = {"services": {"mode-manager": {
        "image": "missing:0.1", "volumes": [{
            "source": str(tmp_path / "missing"), "target": "/etc/rpp/config",
            "read_only": True,
        }],
    }}}
    with patch("deployment.operate.preflight.subprocess.run", return_value=Mock(returncode=1)):
        errors = check_host(compose)
    assert any("missing mount" in error for error in errors)
    assert "Image unavailable: missing:0.1" in errors


def test_preflight_never_starts_stops_or_inspects_robot_services():
    compose = {"services": {"mode-manager": {"image": "rpp-test:0.1", "volumes": []}}}
    with patch("deployment.operate.preflight.subprocess.run", return_value=Mock(returncode=0)) as run:
        assert check_host(compose) == []
    assert run.call_args.args[0] == ["docker", "image", "inspect", "rpp-test:0.1"]


def test_empty_model_directory_is_not_accepted(tmp_path):
    compose = {"services": {"mode-manager": {"image": "test:0.1", "volumes": [{
        "source": str(tmp_path), "target": "/models/semantic", "read_only": True,
    }]}}}
    with patch("deployment.operate.preflight.subprocess.run", return_value=Mock(returncode=0)):
        assert any("model directory is empty" in error for error in check_host(compose))


def test_pi05_preflight_requires_headless_and_existing_runtime_config(tmp_path):
    config = tmp_path / "pi05_deployment.yaml"
    model = tmp_path / "model"
    model.mkdir()
    (model / "weights").write_text("test")
    compose = {"services": {"pi05-policy": {"image": "test:0.1", "volumes": [
        {"source": str(tmp_path), "target": "/etc/rpp/config", "read_only": True},
        {"source": str(model), "target": "/models/pi05", "read_only": True},
    ]}}}
    config.write_text("headless: false\nmodel: /models/pi05\nruntime_config: pi05_runtime.yaml\n")
    with patch("deployment.operate.preflight.subprocess.run", return_value=Mock(returncode=0)):
        errors = check_host(compose)
        assert any("headless must be true" in error for error in errors)
        assert any("runtime_config not found" in error for error in errors)
        (tmp_path / "pi05_runtime.yaml").write_text("{}\n")
        config.write_text("headless: true\nmodel: /models/pi05\nruntime_config: pi05_runtime.yaml\n")
        assert check_host(compose) == []
        config.write_text("headless: true\nmodel: /models/pi05\nruntime_config: ../outside.yaml\n")
        assert any("runtime_config not found" in error for error in check_host(compose))
        config.write_text("model: /models/pi05\nruntime_config: pi05_runtime.yaml\n")
        assert any("headless must be true" in error for error in check_host(compose))
        config.write_text("headless: true\nmodel: /elsewhere\nruntime_config: pi05_runtime.yaml\n")
        assert any("invalid deployment configuration" in error for error in check_host(compose))


def test_isolated_online_cpus_are_not_rejected_by_calling_shell_affinity():
    compose = {"services": {"mode-manager": {
        "image": "test:0.1", "volumes": [], "cpuset": "4-11,15",
    }}}
    with patch("deployment.operate.preflight.subprocess.run", return_value=Mock(returncode=0)), \
            patch("deployment.operate.preflight.online_host_cpus", return_value=set(range(16))), \
            patch("os.sched_getaffinity", return_value=set(range(12))) as affinity:
        assert check_host(compose) == []
    affinity.assert_not_called()


@pytest.mark.parametrize("mask", ["0-16", "0,8"])
def test_offline_absent_and_reversed_cpu_ranges_still_fail(mask):
    compose = {"services": {"mode-manager": {
        "image": "test:0.1", "volumes": [], "cpuset": mask,
    }}}
    with patch("deployment.operate.preflight.subprocess.run", return_value=Mock(returncode=0)), \
            patch("deployment.operate.preflight.online_host_cpus", return_value={0, 1, 2, 3, 15}):
        assert any("CPU" in message for message in check_host(compose))


def test_online_cpu_list_is_parsed_and_errors_are_explicit(tmp_path):
    path = tmp_path / "online"
    path.write_text("0-3,12-15\n")
    assert online_host_cpus(path) == {0, 1, 2, 3, 12, 13, 14, 15}
    for invalid in ("", "0-3,broken", "4-1"):
        path.write_text(invalid)
        with pytest.raises(ValueError):
            online_host_cpus(path)
    with pytest.raises(FileNotFoundError):
        online_host_cpus(tmp_path / "missing")


def test_policy_cameras_need_no_usb_device_and_camera_capture_does():
    policy_compose = {"services": {"policy-cameras": {"image": "test:0.1", "volumes": []}}}
    capture_compose = {"services": {"camera-capture": {"image": "test:0.1", "volumes": []}}}
    with patch("deployment.operate.preflight.subprocess.run", return_value=Mock(returncode=0)):
        assert check_host(policy_compose) == []
        capture_errors = check_host(capture_compose)
    assert any("camera-capture: map the discovered USB/video devices" in e for e in capture_errors)


def test_missing_required_accelerator_blocks_and_optional_one_does_not(tmp_path):
    missing = tmp_path / "renderD999"
    compose = {"services": {}, "x-rpp-accelerators": {
        "gpu": {"device": str(missing), "group": 992, "required": True},
        "npu": {"device": str(missing), "group": 992, "required": False},
    }}
    errors = check_host(compose)
    assert f"accelerator gpu: {missing} is missing on this host" in errors
    assert not any("accelerator npu" in error for error in errors)


def test_accelerator_group_must_match_the_host_owner(tmp_path):
    device = tmp_path / "renderD128"
    device.write_text("")
    compose = {"services": {}, "x-rpp-accelerators": {
        "gpu": {"device": str(device), "group": os.getgid() + 1, "required": True}}}
    errors = check_host(compose)
    assert any(f"{device} belongs to group {os.getgid()}, the site declares {os.getgid() + 1}" in error
               for error in errors)


def test_service_mounting_an_accelerator_needs_its_group(tmp_path):
    device = tmp_path / "renderD128"
    device.write_text("")
    compose = {
        "services": {
            "scene-geometry": {"image": "rpp-perception:0.1.0", "devices": [f"{device}:{device}"],
                               "group_add": []},
            "semantic-perception": {"image": "rpp-perception:0.1.0", "devices": [f"{device}:{device}"],
                                    "group_add": [str(os.getgid())]},
        },
        "x-rpp-accelerators": {"gpu": {"device": str(device), "group": os.getgid(), "required": True}},
    }
    errors = check_host(compose)
    assert f"scene-geometry: mounts {device} without its group {os.getgid()}" in errors
    assert not any(error.startswith("semantic-perception: mounts") for error in errors)


def test_intel_vpu_detection_reads_the_loaded_modules(tmp_path):
    modules = tmp_path / "modules"
    modules.write_text("intel_vpu 315392 0 - Live 0x0\nnvidia 1 0 - Live 0x0\n")
    assert intel_vpu_loaded(modules) is True
    modules.write_text("nvidia 1 0 - Live 0x0\n")
    assert intel_vpu_loaded(modules) is False
    assert intel_vpu_loaded(tmp_path / "absent") is False


def test_gripper_yaml_required_only_for_real_robot_hardware(tmp_path):
    compose = {
        "services": {
            "robot-hardware": {
                "image": "rpp-control:0.1.0",
                "volumes": [{
                    "source": str(tmp_path), "target": "/etc/rpp/config", "read_only": True,
                }],
            },
        },
    }
    with patch("deployment.operate.preflight.subprocess.run", return_value=Mock(returncode=0)):
        real_errors = check_host(compose)
        sim_errors = check_host({**compose, "x-rpp-hardware": "simulated"})
    assert any("invalid gripper configuration" in error for error in real_errors)
    assert sim_errors == []
