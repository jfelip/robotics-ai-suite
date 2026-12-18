# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Choice and placement of the camera image panel of the viewer.

The panel shows the last image a simulated camera rendered. It is placed in the lower
right corner of the window, in the view frame, so it stays there as the view moves.
"""

from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import numpy as np

# Panel width as a fraction of the window width, and distance from the window edges.
PANEL_WIDTH = 0.28
PANEL_MARGIN = 0.03
# Distance of the panel from the eye [m]; it only sets the size, not the place, on screen.
PANEL_DISTANCE = 0.5


def next_view(current: Optional[str], names: Sequence[str]) -> Optional[str]:
    """The camera shown after ``current`` when the cameras are cycled.

    The cycle visits the cameras in the order of ``names``, then shows none, then starts again.
    A ``current`` that is no longer a camera restarts the cycle.

    Args:
        current: Name of the camera shown now, or None when none is shown.
        names: Camera names, in cycle order.

    Returns:
        The next camera name, or None after the last one.
    """
    if not names:
        return None
    if current is None:
        return names[0]
    if current not in names:
        return names[0]
    index = list(names).index(current)
    return names[index + 1] if index + 1 < len(names) else None


@dataclass(frozen=True)
class PanelPlacement:
    """Where the image panel sits, in world coordinates.

    Attributes:
        center: Centre of the image [m].
        right: Unit vector along the image x axis, pointing right on screen.
        up: Unit vector pointing up on screen.
        width: Image width on the panel [m].
        height: Image height on the panel [m].
    """

    center: np.ndarray
    right: np.ndarray
    up: np.ndarray
    width: float
    height: float


def panel_placement(view: np.ndarray, window_size: Tuple[int, int], fovy: float,
                    image_aspect: float) -> PanelPlacement:
    """Place an image panel in the lower right corner of the window.

    Args:
        view: Camera-to-world transform of the viewer, SAPIEN convention (x forward,
            y left, z up).
        window_size: Window (width, height) in pixels.
        fovy: Vertical field of view of the viewer [rad].
        image_aspect: Image width divided by its height.

    Returns:
        The panel's centre, screen axes and size in metres.
    """
    forward = view[:3, 0]
    right = -view[:3, 1]
    up = view[:3, 2]
    eye = view[:3, 3]
    window_aspect = window_size[0] / max(window_size[1], 1)
    half_height = PANEL_DISTANCE * np.tan(fovy / 2.0)
    half_width = half_height * window_aspect
    width = 2.0 * half_width * PANEL_WIDTH
    height = width / image_aspect
    x = half_width * (1.0 - PANEL_MARGIN) - width / 2.0
    y = -half_height * (1.0 - PANEL_MARGIN) + height / 2.0
    center = eye + PANEL_DISTANCE * forward + x * right + y * up
    return PanelPlacement(center=center, right=right, up=up, width=width, height=height)
