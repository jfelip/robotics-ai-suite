# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import os
import tempfile

from psv_core.render_backends.utils import get_collada_scale


def create_dummy_collada(path, scale):
    content = f"""<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset>
    <unit meter="{scale}" name="meter"/>
    <up_axis>Z_UP</up_axis>
  </asset>
</COLLADA>
"""
    with open(path, 'w') as f:
        f.write(content)


def test_get_collada_scale():
    with tempfile.TemporaryDirectory() as tmpdir:
        dae_path = os.path.join(tmpdir, "test.dae")

        # Test 0.001
        create_dummy_collada(dae_path, 0.001)
        assert get_collada_scale(dae_path) == 0.001

        # Test 1.0
        create_dummy_collada(dae_path, 1.0)
        assert get_collada_scale(dae_path) == 1.0

        # Test 0.0254 (inches)
        create_dummy_collada(dae_path, 0.0254)
        assert get_collada_scale(dae_path) == 0.0254
