# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
from pathlib import Path

ROOT = Path(__file__).parents[2]


def test_dev_image_builds_no_xr_runtime():
    text = (ROOT / "deployment/images/dev-shell.sh").read_text(encoding="utf-8")
    assert "WiVRn" not in text and "--packages-skip" not in text
    dev = (ROOT / "deployment/images/dev.Dockerfile").read_text(encoding="utf-8")
    assert "wivrn" not in dev and "monado" not in dev


def test_dev_build_never_hides_errors():
    text = (ROOT / "deployment/images/dev-shell.sh").read_text(encoding="utf-8")
    assert "continue-on-error" not in text


def test_dev_deps_ignores_unused_third_party_and_skips_gazebo_bridge():
    text = (ROOT / "deployment/images/dev-shell.sh").read_text(encoding="utf-8")
    assert "deployment.render.repo_manifests --ignore-unused" in text
    assert "ros_gz_bridge" in text
    assert "librealsense2" in text
