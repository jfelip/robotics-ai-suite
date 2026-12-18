# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import json
import hashlib

import pytest

from deployment.release.acceptance import junit_summary
from deployment.qualify.calibration_fixture import configure, ROBOT
from deployment.qualify.camera_integration import configuration
from deployment.release.release_bundle import validate_acceptance, validate_gpu_evidence, main as package_bundle
from deployment.release.verify_bundle import verify


def test_junit_failure_and_empty_suites_are_not_success(tmp_path):
    file = tmp_path / "result.xml"
    for value in ('<testsuites/>', '<testsuite tests="1" failures="1"/>',
                  '<testsuite tests="1" errors="1"/>'):
        file.write_text(value)
        with pytest.raises(ValueError):
            junit_summary(file)
    file.write_text('<testsuites><testsuite tests="3" failures="0" errors="0" skipped="1"/></testsuites>')
    assert junit_summary(file)["tests"] == 3


def test_calibration_fixture_enables_real_mask_and_three_cameras():
    base = {name: {} for name in (
        "fusion_policy", "stability_policy", "input_policy", "persistence", "overlay",
        "apriltag_policy",
    )}
    nodes = configuration()
    config = configure(base, nodes)
    assert len(config["cameras"]) == 3
    assert len(config["tags"]) == 3
    assert nodes["tsdf_esdf_field_stream"]["ros__parameters"]["require_robot_mask"]
    assert nodes["tsdf_esdf_field_stream"]["ros__parameters"]["confirmed_multiview"]
    assert nodes["robot_geometry_mask"]["ros__parameters"]["robot_description"] == ROBOT
    assert "synthetic_base" in ROBOT
    assert config["persistence"]["enabled"] is False


def test_release_bundle_refuses_partial_or_failed_evidence(tmp_path):
    path = tmp_path / "acceptance.json"
    path.write_text(json.dumps({"passed": True, "scope": "offline-pre-cutover", "checks": {}}))
    with pytest.raises(ValueError, match="Incomplete"):
        validate_acceptance(path)
    names = ("deployment", "modes", "executor", "robot-launch", "calibration", "camera-capture",
             "queue", "geometry-mask", "compose", "camera", "calibration-mask")
    evidence = {"passed": True, "scope": "offline-pre-cutover",
                "checks": {name: {"passed": True} for name in names}}
    evidence["checks"]["camera"]["passed"] = False
    path.write_text(json.dumps(evidence))
    with pytest.raises(ValueError, match="Failed"):
        validate_acceptance(path)


def test_build_all_is_driven_by_the_single_source_manifest():
    from pathlib import Path

    from deployment.build.build_all import commands
    from deployment.render.source_manifest import load_manifest

    manifest = Path(__file__).resolve().parents[1] / "runtime.sources.yaml"
    result = commands(manifest, "default", True)
    family_specs = load_manifest(manifest).data["families"]
    families = set(family_specs)
    assert len(result) == len(families)
    assert all(command[-1] == "--verify-only" for command in result)
    assert all(command[command.index("--sources") + 1] == str(manifest) for command in result)
    order = [command[command.index("--family") + 1] for command in result]
    assert set(order) == families
    positions = {name: index for index, name in enumerate(order)}
    for name, spec in family_specs.items():
        for dep in (spec.get("images") or {}).values():
            assert positions[dep] < positions[name], f"{name} must build after {dep}"


def test_bundle_checksum_verification_rejects_modified_and_escaping_paths(tmp_path):
    for name, text in [
        ("manifest.json", '{"status":"pre-cutover-candidate"}'),
        ("runtime.sources.yaml", "schema_version: 1\n"),
    ]:
        (tmp_path / name).write_text(text)
    checksums = "\n".join(
        f"{hashlib.sha256(file.read_bytes()).hexdigest()}  {file.name}"
        for file in sorted(tmp_path.iterdir())
    )
    (tmp_path / "SHA256SUMS").write_text(checksums + "\n")
    assert verify(tmp_path)["status"] == "pre-cutover-candidate"
    (tmp_path / "runtime.sources.yaml").write_text("changed")
    with pytest.raises(ValueError, match="mismatch"):
        verify(tmp_path)
    (tmp_path / "SHA256SUMS").write_text("0" * 64 + "  ../outside\n")
    with pytest.raises(ValueError, match="Invalid"):
        verify(tmp_path)


def test_gpu_evidence_must_match_candidate_images_and_explicit_device(tmp_path):
    path = tmp_path / "gpu.json"
    images = {"perception": {"id": "sha256:vision"}}
    evidence = {
        "passed": True, "production_qualified": False, "scope": "bounded-model-only-gpu-tests",
        "images": {"perception": images["perception"]},
        "checks": {name: {"passed": True, "details": {"execution_devices": ["GPU.0"]}}
                   for name in ("gpu-device", "no-device", "semantic-cpu", "semantic-gpu")},
    }
    path.write_text(json.dumps(evidence))
    assert validate_gpu_evidence(path, images)["production_qualified"] is False
    with pytest.raises(ValueError, match="identities"):
        validate_gpu_evidence(path, {"perception": {"id": "other"}})


def test_gpu_waiver_never_bypasses_required_evidence(tmp_path):
    assert package_bundle([
        "--acceptance", str(tmp_path / "missing.json"),
        "--output", str(tmp_path / "bundle"),
        "--accept-bounded-gpu-with-waivers",
    ]) == 1
    assert not (tmp_path / "bundle").exists()
