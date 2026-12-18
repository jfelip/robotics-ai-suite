# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import pytest
from unittest.mock import MagicMock
import numpy as np
from psv_core.widgets.ik_control import IKControlWidget


@pytest.fixture
def mock_server():
    return MagicMock()


def test_ik_control_init(mock_server):
    widget = IKControlWidget(mock_server, MagicMock())
    assert widget is not None
    mock_server.gui.add_folder.assert_called_with("IK Control")


def test_create_ik_handle(mock_server):
    widget = IKControlWidget(mock_server, MagicMock())

    # Mock callback
    callback = MagicMock()

    widget.create_handle("robot_ik", [0, 0, 0], [1, 0, 0, 0], callback)

    # Verify transform control added
    mock_server.scene.add_transform_controls.assert_called()
    assert widget.handles["robot_ik"] is mock_server.scene.add_transform_controls.return_value


def test_update_handle_pose(mock_server):
    widget = IKControlWidget(mock_server, MagicMock())
    widget.create_handle("robot_ik", [0, 0, 0], [1, 0, 0, 0], lambda p, q: None)

    widget.update_pose("robot_ik", [1, 0, 0], [1, 0, 0, 0])

    np.testing.assert_allclose(widget.handles["robot_ik"].position, [1, 0, 0])
