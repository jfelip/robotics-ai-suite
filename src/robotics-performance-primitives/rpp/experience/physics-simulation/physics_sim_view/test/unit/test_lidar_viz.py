# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import pytest
from unittest.mock import MagicMock
import numpy as np
from psv_core.sensors.lidar import LidarVisualizer


@pytest.fixture
def mock_server():
    return MagicMock()


def test_lidar_viz_init(mock_server):
    viz = LidarVisualizer(mock_server)
    assert viz is not None


def test_update_lidar(mock_server):
    viz = LidarVisualizer(mock_server)

    # Mock LaserScan message
    msg = MagicMock()
    msg.angle_min = -1.57
    msg.angle_max = 1.57
    msg.angle_increment = 0.01
    msg.range_min = 0.1
    msg.range_max = 10.0
    msg.ranges = [1.0] * 314

    viz.update("lidar1", msg, np.eye(4))
    pass
