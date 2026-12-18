# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import numpy as np
from pathlib import Path
import pytest

from deployment.qualify.gpu_checks import box_iou, compare_detections, numeric_difference, latency_summary
from deployment.qualify.gpu_model_tests import remove_test_cache


def test_box_match_requires_same_camera_and_class():
    detection = {"image_id": 1, "category_id": 47, "score": 0.9, "bbox": [0., 0., 20., 20.]}
    report = compare_detections(
        [detection, {**detection, "image_id": 2}],
        [{**detection, "score": 0.8}, {**detection, "category_id": 99}],
    )
    assert report["matched"] == 1
    assert report["unmatched_cpu"] == report["unmatched_gpu"] == 1
    assert report["matches"][0]["score_delta"] == pytest.approx(0.1)
    assert not report["accuracy_qualified"]


def test_iou_and_threshold():
    assert box_iou([0, 0, 1, 1], [0, 0, 1, 1]) == 1
    assert box_iou([0, 0, 1, 1], [2, 2, 1, 1]) == 0
    d = {"image_id": 1, "category_id": 1, "score": 0.01, "bbox": [0, 0, 1, 1]}
    assert compare_detections([d], [d])["cpu_count"] == 0
    assert not compare_detections([d], [d])["comparison_has_evidence"]


def test_numeric_difference_and_rejection():
    report = numeric_difference(np.zeros((10, 8)), np.full((10, 8), 0.01))
    assert report["max_absolute"] == pytest.approx(0.01)
    with pytest.raises(ValueError):
        numeric_difference([float("nan")], [0])
    with pytest.raises(ValueError):
        numeric_difference([0], [0, 1])


def test_first_request_is_not_reported_as_warm_latency():
    result = latency_summary([2.0, 0.4, 0.5])
    assert result["first_inference_ms"] == 2000
    assert result["warm_p50_ms"] == 450
    assert result["warm_samples"] == 2
    assert not result["sustained_performance_qualified"]
    assert latency_summary([2.0])["warm_p50_ms"] is None
    with pytest.raises(ValueError):
        latency_summary([float("nan")])


def test_cleanup_removes_only_dedicated_cache(tmp_path):
    cache = tmp_path / "cache"
    cache.mkdir()
    (cache / "model.blob").write_bytes(b"12345")
    (tmp_path / "report.json").write_text("{}")
    assert remove_test_cache(cache) == 5
    assert not cache.exists()
    assert (tmp_path / "report.json").exists()
    with pytest.raises(ValueError):
        remove_test_cache(tmp_path)


KOBUK_PPA_FPR = "0C0E6AF955CE463C03FC51574D098D70AFBE5E1F"


def test_gpu_recipes_install_from_verified_kobuk_ppa():
    images = Path(__file__).parents[1] / "images"
    recipe = (images / "perception.Dockerfile").read_text()
    assert "ppa.launchpadcontent.net/kobuk-team/intel-graphics/ubuntu noble main" in recipe
    assert KOBUK_PPA_FPR in recipe
    assert "from=gpu_stack" not in recipe
    for pkg in ("intel-opencl-icd", "libze-intel-gpu1", "libze1", "libigc2",
                "intel-media-va-driver-non-free", "libmfx-gen1.2", "libvpl2", "libva2"):
        assert pkg in recipe


def test_no_accelerator_debs_or_vendor_dir_remain_in_deployment():
    deployment = Path(__file__).parents[1]
    assert not (deployment / "vendor").exists()
    assert list(deployment.rglob("*.deb")) == []


def test_perception_and_npu_recipe_pin_the_same_gpu_ppa_and_npu_driver():
    import re

    root = Path(__file__).parents[2]
    perception = (root / "deployment/images/perception.Dockerfile").read_text()
    npu_recipe = (root / "scripts/recipes/npu-openvino.docker.sh").read_text()

    assert "ppa.launchpadcontent.net/kobuk-team/intel-graphics/ubuntu noble main" in npu_recipe
    assert KOBUK_PPA_FPR in npu_recipe
    for package in ("libze1", "libze-intel-gpu1", "intel-opencl-icd",
                    "libigc2", "libigdfcl2", "libigdgmm12"):
        assert package in npu_recipe

    perception_url = re.search(
        r"^ARG NPU_DRIVER_URL=(https://github\.com/intel/linux-npu-driver/releases/download/\S+)$",
        perception,
        re.MULTILINE,
    )
    perception_sha = re.search(
        r"^ARG NPU_DRIVER_SHA256=([0-9a-f]{64})$", perception, re.MULTILINE
    )
    recipe_sha = re.search(r'^NPU_DRIVER_SHA256="([0-9a-f]{64})"$', npu_recipe, re.MULTILINE)
    assert perception_url and perception_sha and recipe_sha
    assert perception_sha.group(1) == recipe_sha.group(1)
    assert "sha256sum --check --strict" in perception
    assert "ENV ZE_ENABLE_ALT_DRIVERS=libze_intel_gpu.so.1,libze_intel_npu.so" in perception

    # The developer image inherits the kobuk PPA from the perception runtime and installs
    # the oneVPL, Level Zero, and VA development packages without vendored .debs.
    dev = (root / "deployment/images/dev.Dockerfile").read_text()
    assert "libvpl-dev libze-dev libva-dev" in dev
    assert "from=gpu_stack" not in dev and "from=npu_stack" not in dev
    assert "COPY vendor/intel-gpu-stack" not in dev and "COPY images/vendor" not in dev
    assert not (root / ".devcontainer/devcontainer.jazzy.dockerfile").exists()


def test_openvino_perception_and_npu_recipe_versions_match():
    import re

    root = Path(__file__).parents[2]
    perception = (root / "deployment/images/perception.Dockerfile").read_text()
    npu_recipe = (root / "scripts/recipes/npu-openvino.docker.sh").read_text()
    perception_match = re.search(r"openvino==([0-9]+\.[0-9]+\.[0-9]+)", perception)
    recipe_match = re.search(r'OPENVINO_VERSION="([0-9]+\.[0-9]+\.[0-9]+)"', npu_recipe)
    assert perception_match and recipe_match
    assert perception_match.group(1) == recipe_match.group(1)
