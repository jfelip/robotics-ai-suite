# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""What the render node hands the viewer every frame."""

from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple

import numpy as np
from psv_core.viewer.hud import HudData

LinkPose = Tuple[Sequence[float], Sequence[float]]


@dataclass
class CameraOverlay:
    """A simulated camera as the viewer draws it.

    Attributes:
        name: Camera name.
        frame_id: TF frame the camera is attached to.
        pose: Camera-to-world transform, OpenGL convention; None while TF has no pose.
        width: Image width in pixels.
        height: Image height in pixels.
        fx: Focal length in pixels along x.
        fy: Focal length in pixels along y.
        cx: Principal point column in pixels.
        cy: Principal point row in pixels.
        rate: Images published per second, or None before the first image.
        encoding: Encoding of the published image, for example 'rgb8'.
        topic: Topic the image is published to.
        image: Last color image the camera rendered, RGB uint8, or None before the first.
        serial: Count of the camera's renders; a new image has a new serial.
    """

    name: str
    frame_id: str
    pose: Optional[np.ndarray]
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    rate: Optional[float] = None
    encoding: str = ''
    topic: str = ''
    image: Optional[np.ndarray] = None
    serial: int = 0


@dataclass
class ViewerSceneData:
    """Latest simulation data for the viewer.

    Attributes:
        link_poses: ``{(body, link): (position, xyzw quaternion)}`` of the link frames.
        contacts: ``physics_sim_interfaces/ContactInfo`` messages of the latest state.
        urdf_paths: ``{body: URDF file}``, for the collision meshes.
        static_bodies: Bodies that cannot be dragged.
        cameras: ``{name: CameraOverlay}`` of the simulated cameras, filled while the
            camera overlay is on.
        hud: Display values.
    """

    link_poses: Dict[Tuple[str, str], LinkPose] = field(default_factory=dict)
    contacts: List[Any] = field(default_factory=list)
    urdf_paths: Dict[str, str] = field(default_factory=dict)
    static_bodies: Set[str] = field(default_factory=set)
    cameras: Dict[str, CameraOverlay] = field(default_factory=dict)
    hud: HudData = field(default_factory=HudData)
