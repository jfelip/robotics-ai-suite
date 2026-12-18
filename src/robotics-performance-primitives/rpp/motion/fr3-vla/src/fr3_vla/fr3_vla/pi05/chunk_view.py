# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Publish each predicted action chunk for the action-chunk executor's visualization.

The executor's visualizer draws a chunk from its wire format, ``[observation stamp, actions
flattened]`` with the joint-velocity actions and the gripper per row. The runtime sends
its policy chunk there with the arm velocities scaled as the leader path scales them. A
visualization-only executor reads this topic (see ``config/chunk_viewer.yaml``) and drives
no command output.
"""

from __future__ import annotations

import numpy as np
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


class ChunkViewPublisher:
    """Publish predicted chunks on the executor input topic; silent when disabled."""

    def __init__(self, node: Node, cfg: dict | None, arm_dof: int) -> None:
        cfg = dict(cfg or {})
        self._node = node
        self._arm_dof = arm_dof
        self._pub = (
            node.create_publisher(
                Float64MultiArray, str(cfg.get("topic", "/vla/action_chunk")), 1
            )
            if bool(cfg.get("enabled", False))
            else None
        )

    def publish(self, chunk: np.ndarray, speed_scale: float) -> None:
        if self._pub is None:
            return
        actions = np.asarray(chunk, dtype=np.float64)
        if actions.ndim == 3:
            actions = actions[0]
        actions = actions[:, : self._arm_dof + 1].copy()
        if actions.ndim != 2 or actions.shape[1] != self._arm_dof + 1:
            return
        actions[:, : self._arm_dof] *= speed_scale
        stamp = self._node.get_clock().now().nanoseconds * 1e-9
        self._pub.publish(
            Float64MultiArray(data=[stamp, *actions.reshape(-1).tolist()])
        )
