# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import os
import pytest

from physics_sim_py.provider_loader import PROVIDER_MODULES, load_provider_type, provider_names


EXPECTED_PROVIDERS = {
    'pybullet',
    'mujoco',
    'gazebo',
    'superdex',
    'genesis',
    'maniskill',
}


def test_provider_registry_is_entry_point_only():
    """Core provider discovery must not contain engine import fallbacks."""
    assert PROVIDER_MODULES == {}
    assert set(provider_names()) <= EXPECTED_PROVIDERS


def test_installed_pybullet_provider_loads():
    """The shipped provider exposes a loadable simulation class."""
    if 'pybullet' not in provider_names():
        pytest.skip('pybullet provider is not installed')
    provider_type = load_provider_type('pybullet')
    assert provider_type.__name__.startswith('PhysicsSimulation')


def test_selected_provider_loads():
    """Load only the provider selected by the provider-specific CI job."""
    provider_name = os.environ.get('PHYSICS_SIM_PROVIDER')
    if not provider_name:
        pytest.skip('set PHYSICS_SIM_PROVIDER in a provider-specific CI job')
    provider_type = load_provider_type(provider_name)
    assert provider_type.__name__.startswith('PhysicsSimulation')
