# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

from pathlib import Path

import pytest
import yaml

from deployment.render.camera_config import ConfigurationError
from deployment.render.repo_manifests import render as render_lists
from deployment.render.site_repos import family_repositories, site_families, site_import_list
from deployment.render.source_manifest import load_manifest

ROOT = Path(__file__).resolve().parents[2]
MANIFEST = ROOT / "deployment" / "runtime.sources.yaml"
DEMO = {"schema_version": 1, "project": "demo", "hardware": "simulated",
        "profiles": ["sim-manipulation"]}


def _entries(text):
    return yaml.safe_load(text.split("\n", 2)[2])["repositories"]


def test_demo_site_imports_only_the_repositories_its_services_run_from():
    manifest = load_manifest(MANIFEST)
    families = site_families(DEMO)
    assert families == {"simulation", "perception", "control", "orchestration", "ui", "calibration"}
    assert "xr" not in families and "capture" not in families
    repos = family_repositories(manifest, families)
    assert repos == {"franka-ros2", "franka_description"}
    assert "realsense-ros" not in repos
    assert "workspace" not in repos


def test_demo_import_list_is_pinned_to_the_manifest_and_skips_the_checkout_itself():
    manifest = load_manifest(MANIFEST)
    entries = _entries(site_import_list(manifest, DEMO))
    full = yaml.safe_load(render_lists(manifest))["repositories"]
    assert entries and "workspace" not in entries
    assert len(entries) <= len(full)
    for key, entry in entries.items():
        assert full[key] == entry, key
    ui_only = _entries(site_import_list(manifest, {
        "schema_version": 1, "project": "ui", "profiles": ["robot-viewer"],
    }))
    assert len(ui_only) < len(full)
    assert set(ui_only) == {"third_party/franka_description"}


def test_site_without_profiles_writes_the_full_third_party_list(tmp_path):
    from deployment.render.site_repos import main

    manifest = load_manifest(MANIFEST)
    site = tmp_path / "site.yaml"
    site.write_text(yaml.safe_dump({k: v for k, v in DEMO.items() if k != "profiles"}))
    output = tmp_path / "repos.repos"
    assert main(["--site", str(site), "--output", str(output)]) == 0
    assert output.is_file()
    assert _entries(output.read_text(encoding="utf-8")) == yaml.safe_load(
        render_lists(manifest)
    )["repositories"]


def test_unknown_image_family_is_rejected():
    with pytest.raises(ConfigurationError, match="Unknown image families"):
        site_import_list(load_manifest(MANIFEST), dict(DEMO, image_families=["not-a-family"]))
