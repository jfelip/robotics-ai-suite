# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""URDF collision geometry shared by the web viewer and the render-engine viewer."""

import numpy as np
from psv_core.collision_geometry import origin_to_matrix, parse_collision_geometry, rpy_to_matrix
import pytest

URDF = """<robot name="r">
  <link name="body">
    <collision>
      <origin xyz="0.1 0 0.2" rpy="0 0 1.5707963267948966"/>
      <geometry><box size="0.2 0.4 0.6"/></geometry>
    </collision>
    <collision><geometry><cylinder radius="0.05" length="0.3"/></geometry></collision>
  </link>
  <link name="ball">
    <collision><geometry><sphere radius="0.1"/></geometry></collision>
    <collision><geometry><mesh filename="missing.stl"/></geometry></collision>
  </link>
  <link name="visual_only"><visual><geometry><box size="1 1 1"/></geometry></visual></link>
</robot>
"""


def test_rpy_matches_fixed_axis_rotations():
    np.testing.assert_allclose(rpy_to_matrix((0, 0, np.pi / 2)) @ [1, 0, 0], [0, 1, 0],
                               atol=1e-12)
    np.testing.assert_allclose(rpy_to_matrix((np.pi / 2, 0, 0)) @ [0, 1, 0], [0, 0, 1],
                               atol=1e-12)
    roll, pitch, yaw = 0.3, -0.2, 0.7
    rx = rpy_to_matrix((roll, 0, 0))
    ry = rpy_to_matrix((0, pitch, 0))
    rz = rpy_to_matrix((0, 0, yaw))
    np.testing.assert_allclose(rpy_to_matrix((roll, pitch, yaw)), rz @ ry @ rx, atol=1e-12)


def test_origin_defaults_to_identity():
    np.testing.assert_allclose(origin_to_matrix(None), np.eye(4))


def test_parse_collision_geometry(tmp_path):
    path = tmp_path / 'r.urdf'
    path.write_text(URDF, encoding='utf-8')
    shapes = parse_collision_geometry(str(path))
    assert set(shapes) == {'body', 'ball'}
    box, cylinder = shapes['body']
    np.testing.assert_allclose(box['offset_T'][:3, 3], [0.1, 0, 0.2])
    np.testing.assert_allclose(box['offset_T'][:3, :3] @ [1, 0, 0], [0, 1, 0], atol=1e-12)
    np.testing.assert_allclose(box['mesh'].extents, [0.2, 0.4, 0.6])
    assert cylinder['mesh'].extents[2] == pytest.approx(0.3)
    assert len(shapes['ball']) == 1  # the missing mesh file is skipped


def test_missing_or_broken_file_gives_no_shapes(tmp_path):
    assert parse_collision_geometry(str(tmp_path / 'none.urdf')) == {}
    broken = tmp_path / 'broken.urdf'
    broken.write_text('<robot', encoding='utf-8')
    assert parse_collision_geometry(str(broken)) == {}
