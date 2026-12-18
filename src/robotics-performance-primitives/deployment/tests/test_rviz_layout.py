# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

from pathlib import Path

import pytest
import yaml

from deployment.render.camera_config import ConfigurationError
from deployment.render.rviz_layout import compressed_camera_view, release_manipulation_view

ROOT = Path(__file__).resolve().parents[2]
MANIPULATION = ROOT / "rpp/motion/object-manipulation-primitives/object-manipulation-primitives/config/manipulation_operator.rviz"
ROBOT = ROOT / "rpp/robot-descriptions/robot-panda-umi/panda_umi_demo.rviz"


def _robot_view(cameras=5, esdf=True):
    displays = [
        {"Class": "rviz_default_plugins/TF", "Name": "TF"},
        {"Class": "rviz_common/Group", "Name": "Cameras", "Enabled": True, "Displays": [
            {"Class": "rviz_default_plugins/Image", "Name": f"Camera {i}", "Enabled": True}
            for i in range(cameras)] + [{"Class": "rviz_default_plugins/DepthCloud", "Name": "Depth"}]},
    ]
    if esdf:
        displays.append({"Class": "rviz_default_plugins/PointCloud2", "Name": "ESDF"})
    return yaml.safe_dump({"Visualization Manager": {"Displays": displays}})


def _manipulation_view():
    return yaml.safe_dump({"Panels": [{"Class": "object_manipulation_primitives_rviz/Manipulation"}],
                           "Visualization Manager": {"Displays": [{"Class": "rviz_default_plugins/Grid", "Name": "Grid"}]}})


DOCK_LAYOUT = yaml.safe_dump({"Window Geometry": {"QMainWindow State": "00ff", "Front Left [+Y]": {"collapsed": False}}})


def test_merged_view_adds_esdf_tf_and_the_five_cameras_to_the_manipulation_view():
    merged = yaml.safe_load(release_manipulation_view(_manipulation_view(), _robot_view(), DOCK_LAYOUT))
    names = [d["Name"] for d in merged["Visualization Manager"]["Displays"]]
    assert names == ["Grid", "ESDF", "TF", "Cameras"]
    cameras = merged["Visualization Manager"]["Displays"][-1]["Displays"]
    assert len(cameras) == 5 and all(c["Class"] == "rviz_default_plugins/Image" for c in cameras)
    assert merged["Panels"][0]["Class"] == "object_manipulation_primitives_rviz/Manipulation"
    assert merged["Window Geometry"]["QMainWindow State"] == "00ff"


def test_merge_refuses_a_robot_view_whose_contract_changed():
    with pytest.raises(ConfigurationError, match="image displays"):
        release_manipulation_view(_manipulation_view(), _robot_view(cameras=4), DOCK_LAYOUT)
    with pytest.raises(ConfigurationError, match="ESDF"):
        release_manipulation_view(_manipulation_view(), _robot_view(esdf=False), DOCK_LAYOUT)


@pytest.mark.skipif(not (MANIPULATION.is_file() and ROBOT.is_file()), reason="repositories not imported")
def test_merge_of_the_pinned_views_has_no_system_monitor_and_all_required_displays():
    dock = (ROOT / "deployment/config/ui/manipulation_dock_layout.yaml").read_text()
    merged = release_manipulation_view(MANIPULATION.read_text(), ROBOT.read_text(), dock)
    assert "rpp_system_monitor" not in merged
    names = [d.get("Name") for d in yaml.safe_load(merged)["Visualization Manager"]["Displays"]]
    assert {"ESDF", "TF", "Cameras"} <= set(names)


def test_compressed_camera_view_uses_base_topics_and_compressed_transport():
    cameras = [
        {"Class": "rviz_default_plugins/Image", "Name": f"cam{i}",
         "Topic": {"Value": f"/cam{i}/color/image_raw_c"}, "Transport Hint": "compressed"}
        for i in range(5)
    ]
    view = {"Visualization Manager": {"Displays": [
        {"Class": "rviz_common/Group", "Name": "Cameras", "Displays": cameras}]}}
    result = yaml.safe_load(compressed_camera_view(yaml.safe_dump(view)))
    displays = result["Visualization Manager"]["Displays"][0]["Displays"]
    assert [d["Topic"]["Value"] for d in displays] == [f"/cam{i}/color/image_raw" for i in range(5)]
    assert all(d["Transport Hint"] == "compressed" for d in displays)


def test_compressed_camera_view_rejects_missing_cameras():
    view = {"Visualization Manager": {"Displays": [{"Name": "Cameras", "Displays": []}]}}
    with pytest.raises(ConfigurationError):
        compressed_camera_view(yaml.safe_dump(view))
