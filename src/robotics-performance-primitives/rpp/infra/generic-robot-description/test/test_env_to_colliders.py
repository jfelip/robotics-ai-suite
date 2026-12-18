# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Unit tests for simulator-free env_to_colliders_node."""

import ast
import importlib.util
import json
import math
from pathlib import Path

import pytest
import yaml


def _load_module():
    script = (
        Path(__file__).resolve().parents[1] / 'scripts' / 'env_to_colliders_node.py'
    )
    spec = importlib.util.spec_from_file_location('env_to_colliders_node', script)
    mod = importlib.util.module_from_spec(spec)
    assert spec is not None and spec.loader is not None
    spec.loader.exec_module(mod)
    return mod, script


def test_env_to_colliders_has_zero_physics_sim_imports() -> None:
    """ARCH-04: env_to_colliders_node must never import physics_sim packages."""
    _, script = _load_module()
    tree = ast.parse(script.read_text(encoding='utf-8'))
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                assert not alias.name.startswith('physics_sim'), alias.name
        elif isinstance(node, ast.ImportFrom) and node.module:
            assert not node.module.startswith('physics_sim'), node.module


def test_build_colliders_from_cell_and_env_manifest(tmp_path: Path) -> None:
    """Extracts box/cylinder colliders across fixed joints with robot base transform."""
    mod, _ = _load_module()
    cell_pkg = tmp_path / 'pick_and_sort_cell'
    (cell_pkg / 'urdf').mkdir(parents=True)
    (cell_pkg / 'config').mkdir(parents=True)

    (cell_pkg / 'urdf' / 'table.urdf').write_text(
        """<?xml version="1.0"?>
<robot name="table">
  <link name="root">
    <inertial><origin xyz="0 0 0.1" rpy="0 0 0"/><mass value="10.0"/></inertial>
    <collision>
      <origin xyz="0.5 0 -0.4" rpy="0 0 0"/>
      <geometry><box size="1.0 1.6 0.8"/></geometry>
    </collision>
  </link>
  <link name="post">
    <collision>
      <origin xyz="0 0 0.25" rpy="0 0 0"/>
      <geometry><cylinder radius="0.03" length="0.5"/></geometry>
    </collision>
  </link>
  <joint name="root_to_post" type="fixed">
    <parent link="root"/>
    <child link="post"/>
    <origin xyz="0.0 -0.7 0.1" rpy="0 0 0"/>
  </joint>
</robot>
""",
        encoding='utf-8',
    )
    (cell_pkg / 'config' / 'cell_scene.yaml').write_text(
        """bodies:
- name: pick_and_sort_table
  urdf: pick_and_sort_cell/urdf/table.urdf
  pos: [0.0, 0.0, 0.1]
  rot: [0.0, 0.0, 0.0, 1.0]
  fixed: true
  agent: false
- name: dynamic_apple
  urdf: pick_and_sort_cell/urdf/table.urdf
  pos: [0.3, 0.0, 0.2]
  rot: [0.0, 0.0, 0.0, 1.0]
  fixed: false
  agent: false
""",
        encoding='utf-8',
    )
    env_yaml = tmp_path / 'env.yaml'
    env_yaml.write_text(
        """name: test_env
cell:
  scene: pick_and_sort_cell/config/cell_scene.yaml
robots:
  - name: panda_umi
    config_pkg: panda_umi_description
    pos: [0.1, 0.0, 0.0]
    rot: [0.0, 0.0, 0.0, 1.0]
""",
        encoding='utf-8',
    )

    def _resolver(pkg: str) -> str:
        return str(cell_pkg) if pkg == 'pick_and_sort_cell' else ''

    colliders = mod.build_colliders_from_config(
        str(env_yaml),
        body_z_offsets={'pick_and_sort_table': -0.02},
        package_resolver=_resolver,
    )
    # Dynamic apple must be skipped; table box + fixed-joint post cylinder extracted.
    assert [c.name for c in colliders] == [
        'pick_and_sort_table/root_box_0',
        'pick_and_sort_table/post_cylinder_0',
    ]
    box = colliders[0]
    # COM z=0.1 + offset -0.02 = 0.08, inertial z=0.1 => root link z=-0.02, box z=-0.42;
    # robot at x=0.1 => box x = 0.5 - 0.1 = 0.4.
    assert box.position == pytest.approx((0.4, 0.0, -0.42), abs=1e-6)
    assert box.half_extents == pytest.approx((0.5, 0.8, 0.4), abs=1e-6)

    post = colliders[1]
    assert post.position == pytest.approx((-0.1, -0.7, 0.33), abs=1e-6)
    assert post.radius == pytest.approx(0.03)
    assert post.length == pytest.approx(0.5)

    payload = json.loads(mod.collider_to_peg_json(box))
    assert payload['name'] == 'pick_and_sort_table/root_box_0'
    assert payload['type'] == 'box'
    assert payload['half_extents'] == pytest.approx([0.5, 0.8, 0.4])

    # Verify yaw rotation into robot base frame.
    yaw90 = (0.0, 0.0, math.sin(math.pi / 4.0), math.cos(math.pi / 4.0))
    rotated = mod.build_colliders_from_config(
        str(cell_pkg / 'config' / 'cell_scene.yaml'),
        robot_pos=(0.0, 0.0, 0.0),
        robot_rot_xyzw=yaw90,
        package_resolver=_resolver,
    )
    # World (0.5, 0, -0.4) expressed in +90 deg yawed robot frame is (0.0, -0.5, -0.4).
    assert rotated[0].position == pytest.approx((0.0, -0.5, -0.4), abs=1e-6)

    # resolve_robot_spawn_pose reads Environment manifest robots block before scene bodies.
    spawn_pos, spawn_rot = mod.resolve_robot_spawn_pose(
        env_yaml, robot_name='panda_umi', package_resolver=_resolver
    )
    assert spawn_pos == pytest.approx((0.1, 0.0, 0.0))
    assert spawn_rot == pytest.approx((0.0, 0.0, 0.0, 1.0))

    # Scene YAML with a translated, rotated robot + pedestal URDF resolves IK base pose.
    robot_urdf = tmp_path / 'pedestal_robot.urdf'
    robot_urdf.write_text(
        """<?xml version="1.0"?>
<robot name="pedestal_robot">
  <link name="pedestal">
    <inertial><origin xyz="0 0 0.05" rpy="0 0 0"/><mass value="5.0"/></inertial>
  </link>
  <link name="ik_base"/>
  <joint name="mount" type="fixed">
    <parent link="pedestal"/>
    <child link="ik_base"/>
    <origin xyz="0 0 0.25" rpy="0 0 0"/>
  </joint>
</robot>
""",
        encoding='utf-8',
    )
    moved_scene = tmp_path / 'moved_panda_scene.yaml'
    moved_scene.write_text(
        yaml.safe_dump({
            'robot_name': 'panda_umi',
            'include': ['pick_and_sort_cell/config/cell_scene.yaml'],
            'bodies': [{
                'name': '${robot_name}',
                'urdf': str(robot_urdf),
                'pos': [0.2, 0.3, 0.05],
                'rot': list(yaw90),
                'fixed': True,
                'agent': True,
            }],
        }),
        encoding='utf-8',
    )
    moved = mod.build_colliders_from_config(
        str(moved_scene),
        robot_name='panda_umi',
        robot_base_frame='ik_base',
        package_resolver=_resolver,
    )
    # Robot COM at (0.2, 0.3, 0.05) with inertial z=0.05 => pedestal at (0.2, 0.3, 0.0),
    # ik_base at (0.2, 0.3, 0.25) with +90 deg yaw. Table box world pos = (0.5, 0.0, -0.4),
    # delta world = (0.3, -0.3, -0.65) => in +90 deg yaw frame: (-0.3, -0.3, -0.65).
    assert moved[0].position == pytest.approx((-0.3, -0.3, -0.65), abs=1e-6)

    # Diamond/shared include graph (a.yaml and b.yaml both include common.yaml) succeeds.
    shared = tmp_path / 'shared_table.yaml'
    shared.write_text(
        yaml.safe_dump({
            'bodies': [{
                'name': 'shared_box',
                'urdf': 'pick_and_sort_cell/urdf/table.urdf',
                'pos': [0.0, 0.0, 0.1],
                'rot': [0.0, 0.0, 0.0, 1.0],
                'fixed': True,
                'agent': False,
            }],
        }),
        encoding='utf-8',
    )
    branch_a = tmp_path / 'branch_a.yaml'
    branch_a.write_text(yaml.safe_dump({'include': [str(shared)]}), encoding='utf-8')
    branch_b = tmp_path / 'branch_b.yaml'
    branch_b.write_text(yaml.safe_dump({'include': [str(shared)]}), encoding='utf-8')
    diamond = tmp_path / 'diamond.yaml'
    diamond.write_text(
        yaml.safe_dump({'include': [str(branch_a), str(branch_b)]}),
        encoding='utf-8',
    )
    diamond_colliders = mod.build_colliders_from_config(
        str(diamond), package_resolver=_resolver
    )
    assert len(diamond_colliders) == 4
