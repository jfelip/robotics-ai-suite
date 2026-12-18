# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Pi0.5 policy runtime for the Franka FR3 of the Panda UMI robot."""

import numpy as np

# physicalai 0.1.1 casts with np.bool, which NumPy 1.24 removed; NumPy 2 restores it as bool.
if not hasattr(np, "bool"):
    np.bool = bool  # type: ignore[attr-defined]
