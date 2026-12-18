# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import pytest
from unittest.mock import MagicMock
from psv_core.widgets.joint_control import JointControlWidget


@pytest.fixture
def mock_server():
    return MagicMock()


CONTROLLERS = {
    "arm": {
        "group_name": "Arm",
        "joints": ["joint1"],
        "controllers": {
            "arm_position_controller": {
                "type": "forward_command_controller/ForwardCommandController",
                "state": "active",
                "topics": ["/arm_position_controller/commands"],
                "default_topic": "/arm_position_controller/commands",
            },
        },
    },
}


def make_widget(server):
    return JointControlWidget(server, MagicMock(), MagicMock())


def test_joint_control_init(mock_server):
    widget = make_widget(mock_server)
    assert widget is not None
    mock_server.gui.add_folder.assert_called_with("Joint Control")


def test_add_joint_slider(mock_server):
    widget = make_widget(mock_server)

    widget.update_groups(CONTROLLERS, {"joint1": (-1.0, 1.0)}, {})

    # Verify slider added to GUI with the joint limits
    mock_server.gui.add_slider.assert_called_once()
    kwargs = mock_server.gui.add_slider.call_args.kwargs
    assert kwargs["label"] == "joint1"
    assert (kwargs["min"], kwargs["max"]) == (-1.0, 1.0)


def test_update_joint_value(mock_server):
    widget = make_widget(mock_server)
    widget.update_groups(CONTROLLERS, {"joint1": (-1.0, 1.0)}, {})
    slider = widget._groups["arm"]["sliders"]["joint1"]
    slider.disabled = True

    widget.update_joint("joint1", 0.5, 0.0)

    # Position-mode sliders mirror the measured position while disabled.
    assert slider.value == 0.5
