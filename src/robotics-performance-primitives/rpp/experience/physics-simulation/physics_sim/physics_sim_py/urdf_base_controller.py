# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Backwards-compatibility shim — all functionality moved to :mod:`urdf_utils`."""

from physics_sim_py.urdf_utils import (  # noqa: F401
    parse_holonomic_base_config as parse_holonomic_base_config_from_urdf,
)
