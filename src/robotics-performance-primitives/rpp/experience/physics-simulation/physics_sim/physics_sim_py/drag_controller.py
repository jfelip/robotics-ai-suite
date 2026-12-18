# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Spring-damper drag of a body link toward a target point, as viewer drags do.

The controller has no simulator dependency. On each physics step the caller
passes the dragged link's pose and mass; the controller returns the world force
and its application point. The spring is scaled by the mass, so a light object
and a heavy link follow the cursor alike, and it is critically damped.
"""

from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import numpy as np

GRAVITY = np.array([0.0, 0.0, -9.81])


@dataclass
class DragParams:
    """Tuning of the drag spring.

    Attributes:
        stiffness: Acceleration per metre of stretch [1/s^2]; the force is
            ``mass * stiffness * stretch``.
        max_accel: Bound on the force divided by the mass [m/s^2].
        timeout: Wall time without a command after which the drag is released [s].
        gravity_compensation: Add the weight of the dragged mass, so the
            object does not sag below the target.
    """

    stiffness: float = 200.0
    max_accel: float = 30.0
    timeout: float = 0.5
    gravity_compensation: bool = True


@dataclass
class DragTarget:
    """The active drag: which link, where it was grabbed and where it is pulled."""

    body: str
    link: str
    anchor_local: np.ndarray
    target: np.ndarray
    stiffness_scale: float
    stamp: float


def quat_xyzw_to_matrix(quat: Sequence[float]) -> np.ndarray:
    """Rotation matrix of a quaternion in (x, y, z, w) order."""
    x, y, z, w = (float(v) for v in quat)
    n = x * x + y * y + z * z + w * w
    if n < 1e-12:
        return np.eye(3)
    s = 2.0 / n
    return np.array([
        [1.0 - s * (y * y + z * z), s * (x * y - z * w), s * (x * z + y * w)],
        [s * (x * y + z * w), 1.0 - s * (x * x + z * z), s * (y * z - x * w)],
        [s * (x * z - y * w), s * (y * z + x * w), 1.0 - s * (x * x + y * y)],
    ])


class DragController:
    """Holds one drag and computes its spring-damper force.

    Args:
        params: Spring tuning.
    """

    def __init__(self, params: Optional[DragParams] = None) -> None:
        self.params = params or DragParams()
        self._drag: Optional[DragTarget] = None
        self._prev_point: Optional[np.ndarray] = None

    @property
    def drag(self) -> Optional[DragTarget]:
        """Return the active drag, or None."""
        return self._drag

    def command(self, body: str, link: str, anchor_local: Sequence[float],
                target: Sequence[float], stiffness_scale: float, now: float) -> bool:
        """Start or update a drag.

        Args:
            body: Body name.
            link: Link name.
            anchor_local: Grabbed point in the link frame [m].
            target: Pull target in the world frame [m].
            stiffness_scale: Multiplier of the stiffness; values <= 0 count as 1.
            now: Wall time of the command [s].

        Returns:
            True when the command starts a new drag (another body, link or anchor).
        """
        anchor = np.asarray(anchor_local, dtype=float).reshape(3)
        current = self._drag
        new = (current is None or current.body != body or current.link != link
               or not np.allclose(current.anchor_local, anchor))
        if new:
            self._prev_point = None
        self._drag = DragTarget(
            body=body, link=link, anchor_local=anchor,
            target=np.asarray(target, dtype=float).reshape(3),
            stiffness_scale=stiffness_scale if stiffness_scale > 0.0 else 1.0,
            stamp=now)
        return new

    def release(self) -> None:
        """End the drag."""
        self._drag = None
        self._prev_point = None

    def expired(self, now: float) -> bool:
        """Whether the active drag has had no command for longer than the timeout."""
        return self._drag is not None and now - self._drag.stamp > self.params.timeout

    def anchor_world(self, link_pos: Sequence[float],
                     link_quat_xyzw: Sequence[float]) -> np.ndarray:
        """World position of the grabbed point for a link pose."""
        rot = quat_xyzw_to_matrix(link_quat_xyzw)
        return np.asarray(link_pos, dtype=float).reshape(3) + rot @ self._drag.anchor_local

    def compute(self, link_pos: Sequence[float], link_quat_xyzw: Sequence[float],
                mass: float, dt: float) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        """Force for this step.

        Args:
            link_pos: World position of the dragged link frame [m].
            link_quat_xyzw: World orientation of the dragged link frame.
            mass: Mass moved by the drag [kg], for example the link's subtree.
            dt: Physics step [s], for the anchor velocity by finite difference.

        Returns:
            (force [N], application point [m]), both in the world frame, or None
            without an active drag.
        """
        if self._drag is None:
            return None
        point = self.anchor_world(link_pos, link_quat_xyzw)
        if self._prev_point is None or dt <= 0.0:
            velocity = np.zeros(3)
        else:
            velocity = (point - self._prev_point) / dt
        self._prev_point = point

        kp = self.params.stiffness * self._drag.stiffness_scale
        kd = 2.0 * np.sqrt(kp)
        accel = kp * (self._drag.target - point) - kd * velocity
        if self.params.gravity_compensation:
            accel = accel - GRAVITY
        norm = float(np.linalg.norm(accel))
        if norm > self.params.max_accel > 0.0:
            accel = accel * (self.params.max_accel / norm)
        return max(float(mass), 0.0) * accel, point
