# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Check the viewer-neutral world-state contract."""

from physics_sim_interfaces.msg import (
    ContactInfo,
    SimulationLink,
    SimulationObject,
    SimulationState,
)
from rclpy.serialization import deserialize_message, serialize_message


def test_world_state_roundtrip():
    """Nested messages must serialize without importing a viewer."""
    state = SimulationState()
    state.header.frame_id = 'world'
    link = SimulationLink(name='base', mesh_resource='package://example/base.obj')
    link.pose.orientation.w = 1.0
    state.objects = [SimulationObject(name='robot', links=[link])]
    state.contacts = [ContactInfo(body_a='robot', body_b='floor', frame_id='world')]
    restored = deserialize_message(serialize_message(state), SimulationState)
    assert restored == state
    assert restored.objects[0].links[0].name == 'base'
