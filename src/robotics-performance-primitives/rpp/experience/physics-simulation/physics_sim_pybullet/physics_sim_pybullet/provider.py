# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""PyBullet provider entry point for the physics_sim contract.

The provider owns the PyBullet backend implementation. Shared contract and
URDF utilities remain supplied by the physics_sim contract package during the
incremental repository migration.
"""

from .PhysicsSimulationPyBullet import PhysicsSimulationPyBullet

__all__ = ['PhysicsSimulationPyBullet']
