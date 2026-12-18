# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
import json
import time

import pytest
import yaml

from deployment.operate import dev_services as ds


def _site(tmp_path, services, runtime_services, environment=None):
    rendered = tmp_path / "rendered"
    rendered.mkdir()
    compose = {"services": services}
    (rendered / "compose.yaml").write_text(yaml.safe_dump(compose), encoding="utf-8")
    runtime = {"schema_version": 1, "environment": environment or {}, "services": runtime_services}
    (rendered / "runtime.json").write_text(json.dumps(runtime), encoding="utf-8")
    return rendered / "compose.yaml"


def _bind(source, target):
    return {"type": "bind", "source": source, "target": target}


def test_container_paths_map_to_the_mounts_of_the_rendered_site(tmp_path):
    config = tmp_path / "bundle/config"
    services = {"sim-scene": {"volumes": [_bind(str(config), "/etc/rpp/config"),
                                          _bind(str(tmp_path / "cams"), "/etc/rpp/cameras")],
                              "tmpfs": ["/run/rpp:rw,nosuid"]}}
    runtime = {"sim-scene": {"argv": ["ros2", "launch", "x", "y.launch.py",
                                      "config_file:=/etc/rpp/config/nodes/a.yaml",
                                      "--params-file", "/etc/rpp/cameras/b.yaml",
                                      "--socket", "/run/rpp/sock"],
                             "environment": {"SOCK": "/run/rpp/sock"}}}
    compose = _site(tmp_path, services, runtime, environment={"CYCLONEDDS_URI": "file:///etc/rpp/dds.xml"})
    plan = ds.load_plan(compose)
    argv, env = ds.service_argv(plan, "sim-scene", tmp_path / "state")
    assert argv[4] == f"config_file:={config}/nodes/a.yaml"
    assert argv[6] == str(tmp_path / "cams") + "/b.yaml"
    assert argv[8].startswith(str(tmp_path / "state" / "mounts"))
    assert env["SOCK"] == argv[8]
    assert env["CYCLONEDDS_URI"] == "file:///etc/rpp/dds.xml"


def test_start_status_stop_runs_the_argv_in_its_own_group(tmp_path, monkeypatch):
    monkeypatch.setenv("AMENT_PREFIX_PATH", "/opt/ros/jazzy")
    compose = _site(tmp_path, {"idle": {}}, {"idle": {"argv": ["sleep", "60"]}})
    plan = ds.load_plan(compose)
    state = tmp_path / "state"
    assert "started" in ds.start(plan, "idle", state)
    record = ds.status("idle", state)
    assert record is not None and record["argv"] == ["sleep", "60"]
    assert "already running" in ds.start(plan, "idle", state)
    assert "stopped" in ds.stop("idle", state)
    assert ds.status("idle", state) is None
    assert "not running" in ds.stop("idle", state)


def test_a_missing_program_is_reported_with_the_image_hint(tmp_path, monkeypatch):
    monkeypatch.setenv("AMENT_PREFIX_PATH", "/opt/ros/jazzy")
    compose = _site(tmp_path, {"xr": {}}, {"xr": {"argv": ["/opt/rpp/bin/does-not-exist"]}})
    with pytest.raises(ds.ServiceError, match="not in this dev container"):
        ds.start(ds.load_plan(compose), "xr", tmp_path / "state")


def test_ros_must_be_sourced_before_a_service_starts(tmp_path, monkeypatch):
    monkeypatch.delenv("AMENT_PREFIX_PATH", raising=False)
    compose = _site(tmp_path, {"idle": {}}, {"idle": {"argv": ["sleep", "1"]}})
    with pytest.raises(ds.ServiceError, match="ROS is not sourced"):
        ds.start(ds.load_plan(compose), "idle", tmp_path / "state")


def test_with_deps_starts_dependencies_first(tmp_path, monkeypatch):
    monkeypatch.setenv("AMENT_PREFIX_PATH", "/opt/ros/jazzy")
    services = {"base": {}, "top": {"depends_on": {"base": {"condition": "service_started"}}}}
    runtime = {"base": {"argv": ["sleep", "60"]}, "top": {"argv": ["sleep", "60"]}}
    plan = ds.load_plan(_site(tmp_path, services, runtime))
    state = tmp_path / "state"
    ds.start(plan, "top", state, with_deps=True)
    try:
        assert ds.status("base", state) and ds.status("top", state)
        assert [line.split()[0] for line in ds.listing(plan, state)] == ["base", "top"]
    finally:
        ds.stop("top", state)
        ds.stop("base", state)


def test_a_service_outside_the_site_is_refused(tmp_path, monkeypatch):
    monkeypatch.setenv("AMENT_PREFIX_PATH", "/opt/ros/jazzy")
    compose = _site(tmp_path, {"idle": {}}, {"idle": {"argv": ["sleep", "1"]}})
    with pytest.raises(ds.ServiceError, match="not in this site's runtime"):
        ds.start(ds.load_plan(compose), "robot-hardware", tmp_path / "state")


def test_a_file_uri_to_a_mounted_path_is_mapped(tmp_path):
    dds = tmp_path / "dds.xml"
    services = {"idle": {"volumes": [_bind(str(dds), "/etc/rpp/dds.xml")]}}
    runtime = {"idle": {"argv": ["sleep", "1"]}}
    compose = _site(tmp_path, services, runtime, environment={"CYCLONEDDS_URI": "file:///etc/rpp/dds.xml"})
    _, env = ds.service_argv(ds.load_plan(compose), "idle", tmp_path / "state")
    assert env["CYCLONEDDS_URI"] == f"file://{dds}"


def test_unrendered_site_gets_the_render_command(tmp_path):
    site = tmp_path / "sites/sim-manipulation"
    (site / "rendered").mkdir(parents=True)
    with pytest.raises(ds.ServiceError, match="python3 -m deployment.render.compose --config .*site.yaml"):
        ds.load_plan(site / "rendered/compose.yaml")
