# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import pytest
import yaml

from pathlib import Path
from deployment.render.camera_config import ConfigurationError
from deployment.render.prepare_site import (
    canonicalize_controller_parameters, pole_camera_bodies, without_monitor_plugin)


def test_disjoint_ros_wildcard_blocks_are_preserved():
    data = canonicalize_controller_parameters("""
/**:
  controller_manager:
    ros__parameters:
      update_rate: 1000
/**:
  velocity_controller:
    ros__parameters:
      max_velocity: [1.0, 2.0]
""")
    assert set(data["/**"]) == {"controller_manager", "velocity_controller"}
    assert data["/**"]["controller_manager"]["ros__parameters"]["update_rate"] == 1000
    assert data["/**"]["velocity_controller"]["ros__parameters"]["max_velocity"] == [1.0, 2.0]


@pytest.mark.parametrize("text", [
    "/**: {node: {ros__parameters: {rate: 1, rate: 2}}}",
    "/**: {node: {}}\n/**: {node: {}}",
])
def test_conflicting_native_configuration_is_rejected(text):
    with pytest.raises(ConfigurationError, match="Conflicting"):
        canonicalize_controller_parameters(text)


def test_collider_parameters_use_full_scene_in_sim_and_cell_on_hardware(tmp_path):
    from deployment.render.prepare_site import prepare

    manifest = Path(__file__).parents[1] / "runtime.sources.yaml"
    sim_bundle = tmp_path / "sim"
    real_bundle = tmp_path / "real"
    prepare(manifest, sim_bundle, simulation=True)
    prepare(manifest, real_bundle, simulation=False)

    sim_cfg = yaml.safe_load((sim_bundle / "config" / "nodes" / "env-colliders.yaml").read_text())
    sim_params = sim_cfg["env_to_colliders"]["ros__parameters"]
    assert sim_params["env_or_cell_config"] == "/etc/rpp/config/scene/pick_and_sort_scene.yaml"
    assert sim_params["robot_name"] == "panda_umi"
    assert sim_params["robot_base_frame"] == "panda_umi_panda_base_link"
    assert sim_params["robot_urdf"] == "panda_umi_description/urdf/panda_umi_sim.urdf"
    assert sim_params["use_manifest_robot_pose"] is True
    assert sim_params["body_z_offsets_json"] == "{}"
    assert sim_params["use_sim_time"] is True

    real_cfg = yaml.safe_load((real_bundle / "config" / "nodes" / "env-colliders.yaml").read_text())
    real_params = real_cfg["env_to_colliders"]["ros__parameters"]
    assert real_params["env_or_cell_config"] == "pick_and_sort_cell/config/pick_and_sort_cell_scene.yaml"
    assert real_params["robot_name"] == "panda_umi"
    assert real_params["robot_base_frame"] == "panda_umi_panda_base_link"
    assert real_params["robot_urdf"] == "panda_umi_description/urdf/panda_umi_real_ik.urdf"
    assert real_params["use_manifest_robot_pose"] is True
    assert real_params["body_z_offsets_json"] == '{"pick_and_sort_table": -0.0205}'
    assert real_params["use_sim_time"] is False


def test_pole_camera_bodies_are_found_by_their_urdf():
    scene = yaml.safe_dump({"bodies": [
        {"name": "panda_umi", "urdf": "panda_umi_description/urdf/panda_umi_sim.urdf"},
        {"name": "back_yn", "urdf": "panda_umi_description/urdf/objects/pole_camera_back_yn.urdf"},
        {"name": "apple_1", "urdf": "physics_sim/meshes/food/apple/apple.urdf"},
        {"name": "front_yp", "urdf": "panda_umi_description/urdf/objects/pole_camera_front_yp.urdf"},
    ]})
    assert pole_camera_bodies(scene) == ["back_yn", "front_yp"]
    assert pole_camera_bodies("bodies: []") == []


def test_monitor_plugin_is_removed_from_the_robot_rviz_and_the_rest_kept():
    text = yaml.safe_dump({
        "Panels": [{"Class": "rviz_common/Time"}, {"Class": "rpp_system_monitor_rviz/SystemMonitorPanel"}],
        "Visualization Manager": {"Displays": [
            {"Class": "rviz_default_plugins/Grid", "Name": "Grid"},
            {"Class": "rpp_system_monitor_rviz/SystemMonitorOverlay", "Name": "System Monitor Overlay"},
            {"Class": "rviz_common/Group", "Name": "Cameras", "Displays": [
                {"Class": "rviz_default_plugins/Image", "Name": "Hand"},
                {"Class": "rpp_system_monitor_rviz/RichTextOverlay", "Name": "Monitor text"},
            ]},
        ]},
    })
    config = yaml.safe_load(without_monitor_plugin(text))
    assert [panel["Class"] for panel in config["Panels"]] == ["rviz_common/Time"]
    displays = config["Visualization Manager"]["Displays"]
    assert [display["Name"] for display in displays] == ["Grid", "Cameras"]
    assert [display["Name"] for display in displays[1]["Displays"]] == ["Hand"]


def test_simulated_calibration_has_all_four_roles_with_robot_link_frames():
    from deployment.render.prepare_site import simulated_calibration

    def camera(name, link):
        return {"name": name, "serial_number": "x", "color_topic": f"/{name}/color/image_raw",
                "color_info_topic": f"/{name}/color/camera_info",
                "optical_frame": f"{name}_color_optical_frame", "link_frame": link}

    simulation = {"schema_version": 2, "base_frame_id": "panda_umi_panda_base_link",
                  "cameras": [dict(camera(n, f"{n}_camera_link"), expected_encoding="rgb8") for n in ("front_yn", "back_yn", "back_yp")],
                  "tf_policy": {"accepted_topic": "/online_camera_calibration/accepted_tf"},
                  "tags": [{"id": 10, "size_m": 0.128,
                            "pose_in_base": {"translation_m": [0.0, 0.28, 0.012]}}]}
    production = {"cameras": [dict(camera(n, f"{n}_link"), expected_encoding="bgra8") for n in ("front_yn", "back_yn", "back_yp", "front_yp")]}
    document = simulated_calibration(simulation, production)
    assert [c["name"] for c in document["cameras"]] == ["front_yn", "back_yn", "back_yp", "front_yp"]
    assert all(c["link_frame"] == f"{c['name']}_link" for c in document["cameras"])
    assert document["tags"][0]["pose_in_base"]["translation_m"] == [0.0, 0.28, 0.012]
    # The simulated pole cameras put nothing on TF: the calibration owns their frames.
    assert document["tf_policy"] == {"accepted_topic": "/tf_static"}
    assert {c["expected_encoding"] for c in document["cameras"]} == {"rgb8"}


def test_online_calibration_is_seeded_from_the_workspace_rig_config():
    from deployment.render.prepare_site import FILES, WORKSPACE_FILES

    assert "calibration/online.yaml" not in FILES
    name, filename = WORKSPACE_FILES["calibration/online.yaml"]
    assert name == "online_calibration"
    rig = yaml.safe_load((Path(__file__).parents[1] / filename).read_text())
    assert rig["schema_version"] == 2
    assert [c["name"] for c in rig["cameras"]] == ["front_yn", "back_yn", "back_yp", "front_yp"]
    assert all(c["link_frame"] == f"{c['name']}_link" for c in rig["cameras"])
    assert {tag["id"] for tag in rig["tags"]} == {0, 10, 11}


def test_prepare_site_seeds_from_monorepo_subdirectories(tmp_path):
    from deployment.render.prepare_site import prepare

    manifest = Path(__file__).parents[1] / "runtime.sources.yaml"
    bundle = tmp_path / "bundle"
    prepare(manifest, bundle, simulation=True)
    assert (bundle / "sources.json").is_file()
    assert (bundle / "config" / "scene" / "pick_and_sort_scene.yaml").is_file()
    assert (bundle / "config" / "ui" / "manipulation.rviz").is_file()
    assert (bundle / "config" / "calibration" / "online.yaml").is_file()
    pi05 = yaml.safe_load((bundle / "config" / "pi05_deployment.yaml").read_text())
    assert pi05["headless"] is True and pi05["dry_run"] is False
    assert pi05["auto_complete"] is True
    assert (bundle / "config" / pi05["runtime_config"]).is_file()

    real_bundle = tmp_path / "real-bundle"
    prepare(manifest, real_bundle, simulation=False)
    real_pi05 = yaml.safe_load((real_bundle / "config" / "pi05_deployment.yaml").read_text())
    assert real_pi05["headless"] is True and real_pi05["dry_run"] is True
    assert real_pi05["auto_complete"] is True
