# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import pytest
from unittest.mock import MagicMock
import numpy as np
from psv_core.sensors.wrench import WrenchVisualizer


@pytest.fixture
def mock_server():
    return MagicMock()


def test_wrench_viz_init(mock_server):
    viz = WrenchVisualizer(mock_server)
    assert viz is not None


def test_update_wrench(mock_server):
    viz = WrenchVisualizer(mock_server)

    # Mock WrenchStamped message
    msg = MagicMock()
    msg.header.stamp.sec = 10
    msg.header.stamp.nanosec = 0
    msg.wrench.force.x = 10.0
    msg.wrench.force.y = 0.0
    msg.wrench.force.z = 0.0
    msg.wrench.torque.x = 0.0
    msg.wrench.torque.y = 0.0
    msg.wrench.torque.z = 5.0

    viz.update("wrench1", msg, np.eye(4))
    
    # Verify calls
    mock_server.scene.add_line_segments.assert_called()
    mock_server.gui.add_folder.assert_called_with("Wrench: wrench1")
    mock_server.gui.add_uplot.assert_called()


def test_wrench_viz_toggle(mock_server):
    viz = WrenchVisualizer(mock_server)

    # Mock WrenchStamped message
    msg = MagicMock()
    msg.header.stamp.sec = 10
    msg.header.stamp.nanosec = 0
    msg.wrench.force.x = 10.0
    msg.wrench.force.y = 0.0
    msg.wrench.force.z = 0.0
    msg.wrench.torque.x = 0.0
    msg.wrench.torque.y = 0.0
    msg.wrench.torque.z = 5.0

    # 1. First Update
    viz.update("wrench1", msg, np.eye(4))
    assert "wrench1" in viz._uplot_handles
    
    # 2. Remove
    viz.remove("wrench1")
    assert "wrench1" not in viz._uplot_handles
    
    # 3. Second Update (should not crash)
    viz.update("wrench1", msg, np.eye(4))
    assert "wrench1" in viz._uplot_handles
