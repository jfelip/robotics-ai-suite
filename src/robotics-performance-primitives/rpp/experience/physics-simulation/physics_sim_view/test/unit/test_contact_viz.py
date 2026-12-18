# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import pytest
from unittest.mock import MagicMock
import numpy as np
from psv_core.sensors.contact import ContactVisualizer


@pytest.fixture
def mock_server():
    return MagicMock()


def test_contact_viz_init(mock_server):
    viz = ContactVisualizer(mock_server)
    assert viz is not None


def test_update_contacts(mock_server):
    viz = ContactVisualizer(mock_server)

    # Mock ContactInfo messages
    c1 = MagicMock()
    c1.position.x = 1.0
    c1.position.y = 2.0
    c1.position.z = 3.0
    c1.normal.x = 0.0
    c1.normal.y = 0.0
    c1.normal.z = 1.0
    
    c2 = MagicMock()
    c2.position.x = -1.0
    c2.position.y = -2.0
    c2.position.z = -3.0
    c2.normal.x = 0.0
    c2.normal.y = 1.0
    c2.normal.z = 0.0

    contacts = [c1, c2]

    viz.update(contacts)

    # All contacts are drawn as one batched line-segment set.
    mock_server.scene.add_line_segments.assert_called_once()
    args, kwargs = mock_server.scene.add_line_segments.call_args
    assert args[0] == "/contacts/batch"
    assert kwargs['colors'] == (255, 165, 0)
    # Segments run from the contact point against the normal (0.1 m).
    expected = np.array([
        [[1.0, 2.0, 3.0], [1.0, 2.0, 2.9]],
        [[-1.0, -2.0, -3.0], [-1.0, -2.1, -3.0]],
    ])
    np.testing.assert_allclose(kwargs['points'], expected, atol=1e-6)

    # A second update reuses the batched handle.
    viz.update(contacts)
    mock_server.scene.add_line_segments.assert_called_once()


def test_clear_contacts(mock_server):
    viz = ContactVisualizer(mock_server)
    
    # Mock handle
    mock_handle = MagicMock()
    mock_server.scene.add_line_segments.return_value = mock_handle
    
    # Update to create handle
    c1 = MagicMock()
    c1.position.x = 0
    c1.position.y = 0
    c1.position.z = 0
    c1.normal.x = 0
    c1.normal.y = 0
    c1.normal.z = 1
    viz.update([c1])

    assert viz._batch_handle is mock_handle

    # Clear
    viz.clear()

    # Verify handle removed
    mock_handle.remove.assert_called_once()
    assert viz._batch_handle is None
