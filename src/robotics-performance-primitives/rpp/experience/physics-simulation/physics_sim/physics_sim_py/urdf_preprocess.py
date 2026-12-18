# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Backwards-compatibility shim — all functionality moved to :mod:`urdf_utils`."""

from physics_sim_py.urdf_utils import (  # noqa: F401
    maybe_make_floating_urdf,
    maybe_make_floating_urdf_with_report,
    get_root_link_from_xml as get_urdf_root_link,
)
