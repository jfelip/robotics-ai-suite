# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import copy
from pathlib import Path

import pytest
import yaml

from deployment.render.camera_config import ConfigurationError, load_mapping, main, render_camera_bundle


@pytest.fixture
def site(tmp_path):
    example = Path(__file__).parents[1] / "config" / "cameras.example.yaml"
    config = load_mapping(example)
    exterior = [camera for camera in config["cameras"] if camera["role"] != "wrist"]
    online = {
        "schema_version": 2,
        "cameras": [
            {
                "name": camera["role"],
                "serial_number": "old-template-identity",
                "color_topic": f"/{camera['role']}/color/image_raw",
                "color_info_topic": f"/{camera['role']}/color/camera_info",
                "optical_frame": f"{camera['role']}_color_optical_frame",
                "link_frame": f"{camera['role']}_link",
            }
            for camera in exterior
        ],
    }
    config["inputs"] = {"online_calibration": "online.yaml"}
    for name, data in (("site.yaml", config), ("online.yaml", online)):
        (tmp_path / name).write_text(yaml.safe_dump(data), encoding="utf-8")
    return tmp_path / "site.yaml"


def mutate(path, callback):
    value = load_mapping(path)
    callback(value)
    path.write_text(yaml.safe_dump(value), encoding="utf-8")


def test_native_configs_match_usb_registry(site):
    rendered = render_camera_bundle(site)
    assert "policy-cameras.yaml" not in rendered
    assert "config" not in rendered["policy-camera-launch.yaml"]
    assert rendered["online-calibration.yaml"]["cameras"][0]["serial_number"] == "260922300948"
    capture = rendered["camera-capture.yaml"]["/**"]["ros__parameters"]
    assert capture["camera_names"] == ["front_yp", "back_yp", "front_yn", "back_yn", "wrist"]
    assert capture["socket_dir"] == "/run/rpp/camera_shm"
    assert capture["publish_image_raw"] is True
    assert capture["cameras"]["front_yp"] == {
        "serial": "260922300948",
        "model": "D455",
        "color_profile": "1280x720x15",
        "depth_profile": "1280x720x15",
        "enable_depth": True,
    }
    assert capture["cameras"]["wrist"] == {
        "serial": "353322271619",
        "model": "D405",
        "color_profile": "424x240x30",
        "depth_profile": "424x240x30",
        "enable_depth": False,
    }
    assert not rendered["manifest.yaml"]["hardware_identity_verified"]
    assert rendered == render_camera_bundle(site)


def test_d405_replacement_changes_native_configuration(site):
    mutate(site, lambda value: value["cameras"][-1].update(serial="123456789012"))
    capture = render_camera_bundle(site)["camera-capture.yaml"]["/**"]["ros__parameters"]
    assert capture["cameras"]["wrist"]["serial"] == "123456789012"


def test_container_path_supports_dots_and_spaces(site):
    mutate(site, lambda value: value.update(container_config_dir="/srv/rpp.v0.1/site config"))
    rendered = render_camera_bundle(site)
    assert rendered["policy-camera-launch.yaml"]["schema_version"] == 1


@pytest.mark.parametrize("field,value", [
    ("role", "back_yp"), ("serial", "260922306446"),
])
def test_duplicate_identity_rejected(site, field, value):
    mutate(site, lambda config: config["cameras"][0].update({field: value}))
    with pytest.raises(ConfigurationError, match="Duplicate"):
        render_camera_bundle(site)


def test_online_frame_mismatch_rejected(site):
    mutate(site.parent / "online.yaml",
           lambda config: config["cameras"][0].update(link_frame="wrong"))
    with pytest.raises(ConfigurationError, match="link_frame mismatch"):
        render_camera_bundle(site)


def test_unknown_policy_role_rejected(site):
    mutate(site, lambda config: config["policy"].update(exterior_roles=["missing"]))
    with pytest.raises(ConfigurationError, match="not present"):
        render_camera_bundle(site)


@pytest.mark.parametrize("change", [
    lambda config: config.update(unrecognized=True),
    lambda config: config["cameras"][0].update(serial=260922300948),
    lambda config: config["cameras"][0].update(transport="custom"),
    lambda config: config.update(container_config_dir="/etc/../tmp"),
])
def test_schema_and_semantic_errors(site, change):
    mutate(site, change)
    with pytest.raises(ConfigurationError):
        render_camera_bundle(site)


def test_duplicate_yaml_key_rejected(site):
    with site.open("a") as handle:
        handle.write("\ndeployment_id: duplicate\n")
    with pytest.raises(ConfigurationError, match="Duplicate YAML key"):
        render_camera_bundle(site)


def test_input_paths_resolve_against_config_not_cwd(site, monkeypatch):
    monkeypatch.chdir("/")
    assert render_camera_bundle(site)["manifest.yaml"]["deployment_id"] == "panda-umi-workstation"


def test_cli_writes_complete_bundle_and_never_overwrites(site, capsys):
    output = site.parent / "bundle"
    assert main(["--config", str(site), "--output", str(output)]) == 0
    assert len(list(output.iterdir())) == 4
    original = (output / "manifest.yaml").read_text()
    assert main(["--config", str(site), "--output", str(output)]) == 2
    assert "File exists" in capsys.readouterr().err
    assert (output / "manifest.yaml").read_text() == original


def test_invalid_input_does_not_create_output(site):
    mutate(site, lambda config: config["cameras"][0].update(serial="not-digits"))
    output = site.parent / "bundle"
    assert main(["--config", str(site), "--output", str(output)]) == 2
    assert not output.exists()


def test_bundle_without_online_calibration_omits_only_that_document(site, tmp_path):
    site.parent.joinpath("online.yaml").unlink()
    output = tmp_path / "bundle"
    assert main(["--config", str(site), "--output", str(output)]) == 0
    names = {path.name for path in output.iterdir()}
    assert "online-calibration.yaml" not in names
    assert {"camera-capture.yaml", "policy-camera-launch.yaml", "manifest.yaml"} == names


def test_cameras_launch_consumes_rendered_bundle_for_real_and_simulated_wrist(site, tmp_path, monkeypatch):
    import importlib.util
    import sys
    import types

    class _FakeLaunchConfig:
        def __init__(self, name):
            self.name = name

        def perform(self, context):
            return context[self.name]

    class _FakeNode:
        def __init__(self, **kwargs):
            self.kwargs = kwargs

    if "launch" not in sys.modules:
        launch_mod = types.ModuleType("launch")
        launch_mod.LaunchDescription = lambda items: items
        actions_mod = types.ModuleType("launch.actions")
        actions_mod.DeclareLaunchArgument = lambda *a, **k: (a, k)
        actions_mod.OpaqueFunction = lambda **k: k
        subst_mod = types.ModuleType("launch.substitutions")
        subst_mod.LaunchConfiguration = _FakeLaunchConfig
        launch_ros_mod = types.ModuleType("launch_ros")
        launch_ros_actions = types.ModuleType("launch_ros.actions")
        launch_ros_actions.Node = _FakeNode
        for mod_name, mod in (
            ("launch", launch_mod),
            ("launch.actions", actions_mod),
            ("launch.substitutions", subst_mod),
            ("launch_ros", launch_ros_mod),
            ("launch_ros.actions", launch_ros_actions),
        ):
            monkeypatch.setitem(sys.modules, mod_name, mod)

    launch_path = (
        Path(__file__).parents[2]
        / "rpp/robot-descriptions/robot-panda-umi/panda_umi_description/launch/cameras.launch.py"
    )
    spec = importlib.util.spec_from_file_location("test_cameras_launch", launch_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, "LaunchConfiguration", _FakeLaunchConfig)
    monkeypatch.setattr(module, "Node", _FakeNode)

    output = tmp_path / "bundle"
    assert main(["--config", str(site), "--output", str(output)]) == 0
    deployment_file = output / "policy-camera-launch.yaml"
    loaded = module.load_camera_deployment(deployment_file)
    assert loaded["use_shm_compressor"] is True

    real_nodes = module._spawn_cameras({
        "deployment_config": str(deployment_file),
        "use_shm_compressor": "true",
        "use_wrist_shm": "true",
    })
    real_by_name = {node.kwargs["name"]: node.kwargs for node in real_nodes}
    assert set(real_by_name) == {"shm_image_compressor", "d405_tf_bridge"}
    assert real_by_name["shm_image_compressor"]["package"] == "rpp_camera_shm"
    shm_params = real_by_name["shm_image_compressor"]["parameters"][0]
    assert shm_params["camera_names"] == ["back_yn", "back_yp", "wrist"]
    assert "/d405/d405/color/shm/region" in shm_params["region_topics"]
    assert "/d405/d405/color/image_raw_c/compressed" in shm_params["output_topics"]

    sim_nodes = module._spawn_cameras({
        "deployment_config": str(deployment_file),
        "use_shm_compressor": "true",
        "use_wrist_shm": "false",
    })
    sim_by_name = {node.kwargs["name"]: node.kwargs for node in sim_nodes}
    assert set(sim_by_name) == {"d405_image_resizer", "shm_image_compressor", "d405_tf_bridge"}
    assert sim_by_name["shm_image_compressor"]["package"] == "rpp_camera_shm"
    assert sim_by_name["d405_image_resizer"]["package"] == "rpp_camera_shm"
    assert sim_by_name["shm_image_compressor"]["parameters"][0]["camera_names"] == [
        "back_yn", "back_yp",
    ]
    assert sim_by_name["d405_image_resizer"]["parameters"][0]["input_topic"] == (
        "/d405/d405/color/image_raw"
    )
