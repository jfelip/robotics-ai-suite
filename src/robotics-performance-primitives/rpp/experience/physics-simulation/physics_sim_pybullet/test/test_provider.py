# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

from physics_sim_pybullet.provider import PhysicsSimulationPyBullet


def test_provider_owns_pybullet_backend_class():
    assert PhysicsSimulationPyBullet.__module__ == (
        'physics_sim_pybullet.PhysicsSimulationPyBullet'
    )
