# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import pytest
from unittest.mock import MagicMock
import numpy as np
from psv_core.sensors.camera import CameraVisualizer


@pytest.fixture
def mock_server():
    return MagicMock()


def test_camera_viz_init(mock_server):
    viz = CameraVisualizer(mock_server)
    assert viz is not None


def test_update_camera(mock_server):
    viz = CameraVisualizer(mock_server)

    # Configure mock slider
    mock_slider = MagicMock()
    mock_slider.value = 1.0
    mock_server.gui.add_slider.return_value = mock_slider

    # Mock image message
    msg = MagicMock()
    msg.height = 100
    msg.width = 100
    msg.encoding = "rgb8"
    msg.data = b"\x00" * (100 * 100 * 3)
    msg.header.stamp.sec = 0
    msg.header.stamp.nanosec = 0
    
    # Mock info message
    info = MagicMock()
    info.k = [100, 0, 50, 0, 100, 50, 0, 0, 1]
    info.width = 100
    info.height = 100
    info.header.frame_id = "cam1_optical_frame"

    viz.update("cam1", msg, info, np.eye(4), "cam1_optical_frame")

    # Verify server call
    mock_server.gui.add_folder.assert_called_with(
        "cam1 (100x100 | cam1_optical_frame | cx:50 cy:50 fx:100 fy:100)")
    mock_server.gui.add_slider.assert_called()
    mock_server.gui.add_text.assert_called()
    mock_server.gui.add_image.assert_called()
    mock_server.scene.add_line_segments.assert_called()



def test_remove_camera(mock_server):
    viz = CameraVisualizer(mock_server)
    viz.remove("cam1")
    pass
