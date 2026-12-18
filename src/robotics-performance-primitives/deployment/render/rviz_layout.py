# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Build the single released RViz view: the manipulation view plus the robot view's ESDF, TF and cameras."""

import yaml

from deployment.render.camera_config import ConfigurationError

ESDF_NAME = "ESDF"
TF_CLASS = "rviz_default_plugins/TF"
CAMERA_GROUP_NAME = "Cameras"
IMAGE_CLASS = "rviz_default_plugins/Image"
CAMERA_COUNT = 5


def release_manipulation_view(manipulation: str, robot: str, dock_layout: str) -> str:
    """Return the manipulation RViz config with the robot view's ESDF, TF and five cameras added.

    The dock layout replaces the pinned window geometry so the camera docks sit where the operator saved them.
    """
    view = yaml.safe_load(manipulation)
    source = yaml.safe_load(robot)
    robot_displays = source["Visualization Manager"]["Displays"]

    esdf = [d for d in robot_displays if d.get("Name") == ESDF_NAME]
    tf = [d for d in robot_displays if d.get("Class") == TF_CLASS]
    groups = [d for d in robot_displays if d.get("Name") == CAMERA_GROUP_NAME]
    if len(esdf) != 1 or len(tf) != 1 or len(groups) != 1:
        raise ConfigurationError("The robot RViz view must contain one ESDF, one TF and one Cameras group")
    cameras = [d for d in groups[0].get("Displays", []) if d.get("Class") == IMAGE_CLASS]
    if len(cameras) != CAMERA_COUNT:
        raise ConfigurationError(f"The robot RViz Cameras group must hold {CAMERA_COUNT} image displays")

    displays = view["Visualization Manager"]["Displays"]
    names = {d.get("Name") for d in displays}
    if ESDF_NAME in names or CAMERA_GROUP_NAME in names:
        raise ConfigurationError("The manipulation RViz view already has an ESDF or Cameras display")
    displays.extend([*esdf, *tf, {**groups[0], "Displays": cameras}])
    layout = yaml.safe_load(dock_layout)
    if not isinstance(layout, dict) or "Window Geometry" not in layout or "QMainWindow State" not in layout["Window Geometry"]:
        raise ConfigurationError("The dock layout must hold Window Geometry with a QMainWindow State")
    view["Window Geometry"] = {**view.get("Window Geometry", {}), **layout["Window Geometry"]}
    return yaml.safe_dump(view, sort_keys=False)


def compressed_camera_view(manipulation: str) -> str:
    """Return the manipulation RViz config with its camera displays on the compressed transport.

    Simulation only: the simulated cameras publish their color images raw and compressed on the
    same base topic, and the displays read the compressed transport so that the images cross
    the link compressed.
    """
    view = yaml.safe_load(manipulation)
    displays = view["Visualization Manager"]["Displays"]
    groups = [d for d in displays if d.get("Name") == CAMERA_GROUP_NAME]
    if len(groups) != 1:
        raise ConfigurationError("The manipulation RViz view must contain one Cameras group")
    cameras = [d for d in groups[0].get("Displays", []) if d.get("Class") == IMAGE_CLASS]
    if len(cameras) != CAMERA_COUNT:
        raise ConfigurationError(f"The Cameras group must hold {CAMERA_COUNT} image displays")
    for camera in cameras:
        topic = camera["Topic"]["Value"]
        if not topic.endswith("/image_raw_c"):
            raise ConfigurationError(f"Unexpected camera topic {topic}")
        camera["Topic"]["Value"] = topic[: -len("_c")]
        camera["Transport Hint"] = "compressed"
    return yaml.safe_dump(view, sort_keys=False)
