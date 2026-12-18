# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import numpy as np
import pytest
import json
import subprocess

from deployment.qualify.camera_integration import compose_document, configuration, run
from deployment.qualify.camera_fixture.patterns import HEIGHT, OUTPUT_HEIGHT, OUTPUT_WIDTH, PADDING
from deployment.qualify.camera_fixture.patterns import WIDTH, color_bgr, depth_mm, packed_payload, resized_bgr
from deployment.qualify.camera_fixture.patterns import usable_esdf_samples


@pytest.mark.parametrize("depth", [False, True])
def test_padded_payload_has_correct_pixel_bytes_and_sentinels(depth):
    raw = packed_payload(1, 10, 3, depth)
    width = WIDTH * (2 if depth else 4)
    rows = np.frombuffer(raw, np.uint8).reshape(HEIGHT, width + PADDING)
    assert (rows[:, width:] == 0xE7).all()
    if depth:
        np.testing.assert_array_equal(rows[:, :width].copy().view("<u2"), depth_mm(1, 10, 3))
    else:
        np.testing.assert_array_equal(rows[:, :width].reshape(HEIGHT, WIDTH, 4)[:, :, :3],
                                      color_bgr(1, 10, 3))


def test_reference_resize_preserves_orientation_and_camera_identity():
    image = resized_bgr(0, 10, 1)
    assert image.shape == (OUTPUT_HEIGHT, OUTPUT_WIDTH, 3)
    np.testing.assert_array_equal(image[0, 0], color_bgr(0, 10, 1)[0, 0])
    np.testing.assert_array_equal(image[-1, -1], color_bgr(0, 10, 1)[-1, -1])
    assert not np.array_equal(image, resized_bgr(1, 10, 1))
    assert not np.array_equal(image, resized_bgr(0, 11, 1))


def test_fixture_has_no_hardware_gpu_or_host_network_access(tmp_path):
    document = compose_document(tmp_path, "rpp-camera-test", "capture:test", "perception:test")
    assert document["networks"]["default"]["internal"]
    assert set(document["services"]) == {"producer", "compressor", "snapshot", "field", "probe"}
    for service in document["services"].values():
        assert not any(key in service for key in ("devices", "gpus", "privileged", "ipc", "pid", "network_mode"))
        assert service["read_only"] and service["cap_drop"] == ["ALL"]
        assert service["environment"]["ROS_DOMAIN_ID"] == "218"
        targets = {volume["target"] for volume in service["volumes"]}
        assert "/run/rpp/camera_shm" in targets
        assert "/var/run/docker.sock" not in targets


def test_no_robot_mask_exception_is_explicitly_synthetic():
    config = configuration()
    field = config["tsdf_esdf_field_stream"]["ros__parameters"]
    assert field["grid_frame_id"] == "synthetic_base"
    assert field["require_robot_mask"] is False
    provider = config["tsdf_esdf_snapshot_provider"]["ros__parameters"]
    assert provider["minimum_observation_count"] == 2
    assert provider["max_image_age_ms"] == 500.0


def test_probe_and_log_failure_still_remove_the_test_project(tmp_path, monkeypatch):
    operations = []

    def execute(command, **kwargs):
        if command[:3] == ["docker", "image", "inspect"]:
            return subprocess.CompletedProcess(command, 0, json.dumps([
                {"Id": "sha256:fixture", "Config": {"Labels": {}}},
            ]), "")
        operation = command[4]
        operations.append(operation)
        if operation == "run":
            return subprocess.CompletedProcess(command, 1, "", "synthetic probe failure")
        if operation == "logs":
            raise subprocess.TimeoutExpired(command, 15)
        return subprocess.CompletedProcess(command, 0, "", "")

    monkeypatch.setattr("deployment.qualify.camera_integration.os.getuid", lambda: 1000)
    monkeypatch.setattr("deployment.qualify.camera_integration.subprocess.run", execute)
    output = tmp_path / "evidence"
    with pytest.raises(RuntimeError):
        run(output, "capture:test", "perception:test")
    assert operations[-1] == "down"
    report = json.loads((output / "report.json").read_text())
    assert report["cleanup_succeeded"]
    assert not report["passed"]
    assert "log_error" in report
    assert "probe failure" in report["error"]


def test_existing_evidence_directory_is_never_overwritten(tmp_path):
    with pytest.raises(FileExistsError):
        run(tmp_path, "capture:test", "perception:test")


def test_esdf_unknown_and_invalid_cells_are_not_consumed_as_usable():
    usable = usable_esdf_samples([0.1, float("inf"), float("inf"), 0.0], [1 | 4, 1 | 64, 2 | 64, 0])
    np.testing.assert_array_equal(usable, [True, False, False, False])


@pytest.mark.parametrize("value,flag", [
    (float("nan"), 64), (-float("inf"), 64), (float("inf"), 1),
])
def test_invalid_esdf_contract_is_not_hidden_as_warmup(value, flag):
    with pytest.raises(AssertionError):
        usable_esdf_samples([value], [flag])
