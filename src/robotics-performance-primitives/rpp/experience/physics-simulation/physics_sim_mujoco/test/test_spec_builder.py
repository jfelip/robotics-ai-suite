# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Unit tests for URDF parsing, normalization, and MjSpec compilation."""

from pathlib import Path

import numpy as np
from physics_sim_mujoco.PhysicsSimulationMujoco import PhysicsSimulationMujoco
from physics_sim_mujoco.spec_builder import convert_dae_to_obj, parse_urdf_metadata
import pytest
import trimesh

FIXED_CHAIN_URDF = """<?xml version="1.0"?>
<robot name="fixed_chain">
  <link name="base">
    <inertial>
      <origin xyz="0.05 0 0" rpy="0 0 0"/>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
    <collision>
      <geometry><box size="0.2 0.2 0.1"/></geometry>
    </collision>
  </link>
  <link name="tip">
    <visual>
      <geometry><sphere radius="0.02"/></geometry>
    </visual>
  </link>
  <joint name="base_to_tip" type="fixed">
    <parent link="base"/>
    <child link="tip"/>
    <origin xyz="0.25 0 0.15" rpy="0 0 0"/>
  </joint>
</robot>
"""

VISUAL_ONLY_TAG_URDF = """<?xml version="1.0"?>
<robot name="apriltag_marker">
  <link name="tag_link">
    <visual>
      <geometry><box size="0.08 0.08 0.002"/></geometry>
    </visual>
  </link>
</robot>
"""


def test_fixed_links_and_visual_only_bodies_compile_cleanly(tmp_path: Path) -> None:
    """fusestatic=false keeps fixed link frames and visual-only URDFs compile."""
    chain_path = tmp_path / 'chain.urdf'
    chain_path.write_text(FIXED_CHAIN_URDF, encoding='utf-8')
    tag_path = tmp_path / 'tag.urdf'
    tag_path.write_text(VISUAL_ONLY_TAG_URDF, encoding='utf-8')

    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        # COM at (0, 0, 1.0) with offset (0.05, 0, 0) => base at (-0.05, 0, 1.0).
        chain_id = sim.add_body('chain', str(chain_path), position=(0.0, 0.0, 1.0), fix_base=True)
        tag_id = sim.add_body('tag', str(tag_path), position=(0.5, 0.2, 0.8), fix_base=True)
        sim.build()

        poses = sim.get_body_link_poses(chain_id)
        assert 'base' in poses
        assert 'tip' in poses
        np.testing.assert_allclose(poses['base'][:3], [-0.05, 0.0, 1.0], atol=1e-5)
        np.testing.assert_allclose(poses['tip'][:3], [0.20, 0.0, 1.15], atol=1e-5)

        tag_pose = sim.get_link_pose(tag_id, 'tag_link')
        assert tag_pose is not None
        np.testing.assert_allclose(tag_pose[0], [0.5, 0.2, 0.8], atol=1e-5)
        assert len(sim.get_links_info(tag_id)) == 1
    finally:
        sim.disconnect()


def test_duplicate_mesh_urdfs_in_same_scene(tmp_path: Path) -> None:
    """Two bodies referencing the same collision mesh compile without name collision."""
    mesh = trimesh.creation.box(extents=(0.08, 0.08, 0.08))
    stl_path = tmp_path / 'cube.stl'
    mesh.export(str(stl_path))

    urdf_text = f"""<?xml version="1.0"?>
<robot name="mesh_cube">
  <link name="cube_link">
    <inertial>
      <mass value="0.5"/>
      <inertia ixx="0.001" ixy="0" ixz="0" iyy="0.001" iyz="0" izz="0.001"/>
    </inertial>
    <collision>
      <geometry><mesh filename="{stl_path}"/></geometry>
    </collision>
  </link>
</robot>
"""
    urdf_path = tmp_path / 'cube.urdf'
    urdf_path.write_text(urdf_text, encoding='utf-8')

    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        a = sim.add_body('cube_a', str(urdf_path), position=(-0.2, 0.0, 0.5), fix_base=False)
        b = sim.add_body('cube_b', str(urdf_path), position=(0.2, 0.0, 0.5), fix_base=False)
        sim.build()
        sim.step()
        pose_a = sim.get_link_pose(a, 'cube_link')
        pose_b = sim.get_link_pose(b, 'cube_link')
        assert pose_a is not None and pose_b is not None
        assert pose_a[0][0] == pytest.approx(-0.2, abs=1e-4)
        assert pose_b[0][0] == pytest.approx(0.2, abs=1e-4)
    finally:
        sim.disconnect()


def test_dae_conversion_caches_obj(tmp_path: Path) -> None:
    """convert_dae_to_obj produces a loadable cached .obj file."""
    dae_text = """<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <library_geometries>
    <geometry id="tri">
      <mesh>
        <source id="pos">
          <float_array id="pos-arr" count="12">0 0 0 1 0 0 0 1 0 0 0 1</float_array>
          <technique_common>
            <accessor source="#pos-arr" count="4" stride="3">
              <param name="X" type="float"/><param name="Y" type="float"/>
              <param name="Z" type="float"/>
            </accessor>
          </technique_common>
        </source>
        <vertices id="verts"><input semantic="POSITION" source="#pos"/></vertices>
        <triangles count="4">
          <input semantic="VERTEX" source="#verts" offset="0"/>
          <p>0 2 1 0 1 3 1 2 3 2 0 3</p>
        </triangles>
      </mesh>
    </geometry>
  </library_geometries>
  <library_visual_scenes>
    <visual_scene id="Scene">
      <node id="Node"><instance_geometry url="#tri"/></node>
    </visual_scene>
  </library_visual_scenes>
  <scene><instance_visual_scene url="#Scene"/></scene>
</COLLADA>
"""
    dae_path = tmp_path / 'tetra.dae'
    dae_path.write_text(dae_text, encoding='utf-8')
    first = convert_dae_to_obj(dae_path)
    second = convert_dae_to_obj(dae_path)
    assert first.is_file()
    assert first.suffix == '.obj'
    assert first == second


def test_dae_conversion_applies_scene_transforms_and_instances(tmp_path: Path) -> None:
    """convert_dae_to_obj applies COLLADA scene-node transforms and repeated instances."""
    dae_text = """<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <library_geometries>
    <geometry id="tri">
      <mesh>
        <source id="pos">
          <float_array id="pos-arr" count="12">0 0 0 1 0 0 0 1 0 0 0 1</float_array>
          <technique_common>
            <accessor source="#pos-arr" count="4" stride="3">
              <param name="X" type="float"/><param name="Y" type="float"/>
              <param name="Z" type="float"/>
            </accessor>
          </technique_common>
        </source>
        <vertices id="verts"><input semantic="POSITION" source="#pos"/></vertices>
        <triangles count="4">
          <input semantic="VERTEX" source="#verts" offset="0"/>
          <p>0 2 1 0 1 3 1 2 3 2 0 3</p>
        </triangles>
      </mesh>
    </geometry>
  </library_geometries>
  <library_visual_scenes>
    <visual_scene id="Scene">
      <node id="InstA">
        <translate>2 0 0</translate>
        <scale>2 1 1</scale>
        <instance_geometry url="#tri"/>
      </node>
      <node id="InstB">
        <translate>-3 0 0</translate>
        <instance_geometry url="#tri"/>
      </node>
    </visual_scene>
  </library_visual_scenes>
  <scene><instance_visual_scene url="#Scene"/></scene>
</COLLADA>
"""
    dae_path = tmp_path / 'transformed_instances.dae'
    dae_path.write_text(dae_text, encoding='utf-8')
    obj_path = convert_dae_to_obj(dae_path)
    loaded = trimesh.load(str(obj_path), force='mesh')
    assert len(loaded.faces) == 8
    np.testing.assert_allclose(loaded.bounds[0], [-3.0, 0.0, 0.0], atol=1e-5)
    np.testing.assert_allclose(loaded.bounds[1], [4.0, 1.0, 1.0], atol=1e-5)


def test_dae_conversion_requires_pycollada(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Missing pycollada raises RuntimeError instead of writing untransformed geometry."""
    import builtins

    dae_path = tmp_path / 'missing_collada_dep.dae'
    dae_path.write_text('<COLLADA><!-- unique-missing-dep-test --></COLLADA>', encoding='utf-8')
    real_import = builtins.__import__

    def _fail_collada(name, *args, **kwargs):
        if name == 'collada':
            raise ImportError('no pycollada')
        return real_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, '__import__', _fail_collada)
    with pytest.raises(RuntimeError, match='pycollada'):
        convert_dae_to_obj(dae_path)


def test_dae_conversion_concurrent_unique_tmp_files(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Concurrent conversions of the same uncached DAE succeed cleanly."""
    from concurrent.futures import ThreadPoolExecutor
    from physics_sim_mujoco import spec_builder

    cache_dir = tmp_path / 'mesh_cache'
    monkeypatch.setattr(spec_builder, 'MESH_CACHE_DIR', cache_dir)

    dae_text = """<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <library_geometries>
    <geometry id="tri">
      <mesh>
        <source id="pos">
          <float_array id="pos-arr" count="12">0 0 0 1 0 0 0 1 0 0 0 1</float_array>
          <technique_common>
            <accessor source="#pos-arr" count="4" stride="3">
              <param name="X" type="float"/><param name="Y" type="float"/>
              <param name="Z" type="float"/>
            </accessor>
          </technique_common>
        </source>
        <vertices id="verts"><input semantic="POSITION" source="#pos"/></vertices>
        <triangles count="4">
          <input semantic="VERTEX" source="#verts" offset="0"/>
          <p>0 2 1 0 1 3 1 2 3 2 0 3</p>
        </triangles>
      </mesh>
    </geometry>
  </library_geometries>
  <library_visual_scenes>
    <visual_scene id="Scene">
      <node id="N"><instance_geometry url="#tri"/></node>
    </visual_scene>
  </library_visual_scenes>
  <scene><instance_visual_scene url="#Scene"/></scene>
</COLLADA>
"""
    dae_path = tmp_path / 'concurrent.dae'
    dae_path.write_text(dae_text, encoding='utf-8')

    with ThreadPoolExecutor(max_workers=6) as pool:
        results = list(pool.map(lambda _: convert_dae_to_obj(dae_path), range(6)))

    assert len(set(results)) == 1
    assert results[0].is_file()
    assert list(cache_dir.glob('*.tmp')) == []
    loaded = trimesh.load(str(results[0]), force='mesh')
    assert len(loaded.faces) == 4


def test_rewritten_urdf_resolves_relative_meshes_from_original_dir(
    tmp_path: Path,
) -> None:
    """Rewritten URDFs in a cache dir resolve relative meshes via original_urdf_path."""
    orig_dir = tmp_path / 'orig'
    meshes_dir = orig_dir / 'meshes'
    cache_dir = tmp_path / 'cache'
    meshes_dir.mkdir(parents=True)
    cache_dir.mkdir(parents=True)

    mesh = trimesh.creation.box(extents=[0.1, 0.1, 0.1])
    mesh_file = meshes_dir / 'cube.obj'
    mesh.export(str(mesh_file), file_type='obj')

    urdf_text = """<?xml version="1.0"?>
<robot name="mesh_body">
  <link name="base_link">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
    <visual>
      <geometry><mesh filename="meshes/cube.obj"/></geometry>
    </visual>
    <collision>
      <geometry><mesh filename="meshes/cube.obj"/></geometry>
    </collision>
  </link>
</robot>
"""
    orig_urdf = orig_dir / 'body.urdf'
    rewritten_urdf = cache_dir / 'rewritten_body.urdf'
    orig_urdf.write_text(urdf_text, encoding='utf-8')
    rewritten_urdf.write_text(urdf_text, encoding='utf-8')

    parsed = parse_urdf_metadata(
        str(rewritten_urdf), original_urdf_path=str(orig_urdf)
    )
    assert parsed.collision_mesh_path == str(mesh_file.resolve()).encode('utf-8')
    assert parsed.visual_mesh_path == str(mesh_file.resolve()).encode('utf-8')
    assert str(mesh_file.resolve()) in parsed.normalized_xml

    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        sim.add_body(
            'cube',
            str(rewritten_urdf),
            fix_base=False,
            original_urdf_path=str(orig_urdf),
        )
        sim.build()
        assert sim._model is not None
        assert sim._model.ngeom >= 1
    finally:
        sim.disconnect()


def test_world_named_root_link_compiles_fixed_and_floating(tmp_path: Path) -> None:
    """Verify URDFs with a 'world' root link compile with fix_base True or False."""
    world_root_urdf = """<?xml version="1.0"?>
<robot name="world_root_robot">
  <link name="world"/>
  <link name="base_link">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
    <collision><geometry><box size="0.1 0.1 0.1"/></geometry></collision>
  </link>
  <joint name="world_to_base" type="fixed">
    <parent link="world"/>
    <child link="base_link"/>
    <origin xyz="0 0 0.5" rpy="0 0 0"/>
  </joint>
</robot>
"""
    urdf_path = tmp_path / 'world_root.urdf'
    urdf_path.write_text(world_root_urdf, encoding='utf-8')
    for fix_base in (True, False):
        sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
        try:
            bid = sim.add_body('r', str(urdf_path), position=(0.0, 0.0, 0.2), fix_base=fix_base)
            sim.build()
            assert sim.get_body_base_frame(bid) == 'world'
            poses = sim.get_body_link_poses(bid)
            assert 'world' in poses and 'base_link' in poses
            np.testing.assert_allclose(poses['base_link'][:3], [0.0, 0.0, 0.7], atol=1e-5)
            sim.step()
        finally:
            sim.disconnect()


def test_urdf_contact_friction_and_single_mimic_equality(tmp_path: Path) -> None:
    """URDF <contact> sets geom friction/condim and <mimic> adds no duplicate equality."""
    urdf_text = """<?xml version="1.0"?>
<robot name="gripper_contact_test">
  <link name="base">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
    <collision><geometry><box size="0.1 0.1 0.1"/></geometry></collision>
  </link>
  <link name="pad_spin">
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.001" ixy="0" ixz="0" iyy="0.001" iyz="0" izz="0.001"/>
    </inertial>
    <collision><geometry><box size="0.02 0.02 0.05"/></geometry></collision>
    <contact>
      <lateral_friction value="1.2"/>
      <spinning_friction value="0.1"/>
    </contact>
  </link>
  <link name="pad_roll">
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.001" ixy="0" ixz="0" iyy="0.001" iyz="0" izz="0.001"/>
    </inertial>
    <collision><geometry><box size="0.02 0.02 0.05"/></geometry></collision>
    <contact>
      <lateral_friction value="0.9"/>
      <spinning_friction value="0.02"/>
      <rolling_friction value="0.003"/>
    </contact>
  </link>
  <joint name="f1" type="prismatic">
    <parent link="base"/>
    <child link="pad_spin"/>
    <axis xyz="0 1 0"/>
    <limit lower="0.0" upper="0.04" effort="20.0" velocity="0.2"/>
  </joint>
  <joint name="f2" type="prismatic">
    <parent link="base"/>
    <child link="pad_roll"/>
    <axis xyz="0 -1 0"/>
    <limit lower="0.0" upper="0.04" effort="20.0" velocity="0.2"/>
    <mimic joint="f1" multiplier="1.0" offset="0.0"/>
  </joint>
</robot>
"""
    urdf_path = tmp_path / 'gripper.urdf'
    urdf_path.write_text(urdf_text, encoding='utf-8')

    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        bid = sim.add_body('g', str(urdf_path), fix_base=True, agent=True)
        sim.build()
        model = sim._model
        assert model is not None
        assert model.neq == 1

        link_bodies = sim._bodies[bid].link_to_mj_body_id
        geom_by_link = {}
        for gid in range(model.ngeom):
            for lname, mj_bid in link_bodies.items():
                if int(model.geom_bodyid[gid]) == mj_bid:
                    geom_by_link[lname] = gid

        assert int(model.geom_condim[geom_by_link['base']]) == 3
        assert int(model.geom_condim[geom_by_link['pad_spin']]) == 4
        np.testing.assert_allclose(
            model.geom_friction[geom_by_link['pad_spin']][:2], [1.2, 0.1], atol=1e-6
        )
        assert int(model.geom_condim[geom_by_link['pad_roll']]) == 6
        np.testing.assert_allclose(
            model.geom_friction[geom_by_link['pad_roll']], [0.9, 0.02, 0.003], atol=1e-6
        )
    finally:
        sim.disconnect()


def test_cable_elasticity_configures_passive_spring_joints(tmp_path: Path) -> None:
    """cable_elasticity applies bend/twist stiffness, damping, and omits motors."""
    cable_urdf = """<?xml version="1.0"?>
<robot name="mini_cable">
  <link name="seg0">
    <inertial>
      <mass value="0.01"/>
      <inertia ixx="1e-5" ixy="0" ixz="0" iyy="1e-5" iyz="0" izz="1e-5"/>
    </inertial>
    <collision><geometry><cylinder radius="0.004" length="0.04"/></geometry></collision>
  </link>
  <link name="seg1">
    <inertial>
      <mass value="0.01"/>
      <inertia ixx="1e-5" ixy="0" ixz="0" iyy="1e-5" iyz="0" izz="1e-5"/>
    </inertial>
    <collision><geometry><cylinder radius="0.004" length="0.04"/></geometry></collision>
  </link>
  <link name="seg2">
    <inertial>
      <mass value="0.01"/>
      <inertia ixx="1e-5" ixy="0" ixz="0" iyy="1e-5" iyz="0" izz="1e-5"/>
    </inertial>
    <collision><geometry><cylinder radius="0.004" length="0.04"/></geometry></collision>
  </link>
  <joint name="cable_bend_0" type="revolute">
    <parent link="seg0"/>
    <child link="seg1"/>
    <origin xyz="0.04 0 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.5" upper="1.5" effort="1.0" velocity="10.0"/>
  </joint>
  <joint name="cable_twist_1" type="revolute">
    <parent link="seg1"/>
    <child link="seg2"/>
    <origin xyz="0.04 0 0" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="-1.5" upper="1.5" effort="1.0" velocity="10.0"/>
  </joint>
</robot>
"""
    urdf_path = tmp_path / 'cable.urdf'
    urdf_path.write_text(cable_urdf, encoding='utf-8')

    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        bid = sim.add_body(
            'cable',
            str(urdf_path),
            position=(0.0, 0.0, 0.5),
            fix_base=True,
            agent=False,
            options={
                'cable_elasticity': {
                    'bend': 0.35,
                    'twist': 0.9,
                    'damping': 0.04,
                    'armature': 0.002,
                    'passive': True,
                },
            },
        )
        sim.build()
        model = sim._model
        assert model is not None
        assert model.nu == 0
        entry = sim._bodies[bid]
        specs_by_name = {spec.name: spec for spec in entry.joint_specs}
        bend_spec = specs_by_name['cable_bend_0']
        twist_spec = specs_by_name['cable_twist_1']
        assert bend_spec.mj_actuator_id == -1
        assert twist_spec.mj_actuator_id == -1
        assert float(model.jnt_stiffness[bend_spec.mj_joint_id]) == pytest.approx(0.35)
        assert float(model.jnt_stiffness[twist_spec.mj_joint_id]) == pytest.approx(0.9)
        assert float(model.dof_damping[bend_spec.dof_adr]) == pytest.approx(0.04)
        assert float(model.dof_armature[bend_spec.dof_adr]) == pytest.approx(0.002)
        # Commands on passive (actuator-less) joints must be ignored without IndexError.
        sim.set_body_joints_control_command(bid, [0, 1], [0.5, -0.5], 'joint_pos')
        sim.set_body_joints_control_command(bid, [0, 1], [0.1, -0.1], 'joint_vel')
        sim.set_body_joints_control_command(bid, [0, 1], [0.2, -0.2], 'joint_eff')
        for _ in range(10):
            sim.step()
    finally:
        sim.disconnect()


def test_mujoco_flexcomp_cloth_and_soft_solid_compile_and_settle() -> None:
    """mujoco_flexcomp spawns 2D cloth and 3D soft solids and exposes vertex poses."""
    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        sim.add_body('ground', '', position=(0.0, 0.0, 0.0), fix_base=True)
        cloth_id = sim.add_body(
            'cloth',
            '',
            position=(0.0, 0.0, 0.06),
            fix_base=False,
            options={
                'mujoco_flexcomp': {
                    'name': 'napkin',
                    'type': 'grid',
                    'count': [5, 5, 1],
                    'spacing': [0.035, 0.035, 0.035],
                    'dim': 2,
                    'radius': 0.003,
                    'mass': 0.08,
                    'damping': 0.05,
                    'rgba': [0.2, 0.5, 0.85, 1.0],
                },
            },
        )
        soft_id = sim.add_body(
            'soft_gasket',
            '',
            position=(0.35, 0.0, 0.06),
            fix_base=False,
            options={
                'mujoco_flexcomp': {
                    'name': 'gasket',
                    'type': 'box',
                    'count': [3, 3, 3],
                    'spacing': [0.02, 0.02, 0.02],
                    'dim': 3,
                    'radius': 0.003,
                    'mass': 0.06,
                    'damping': 0.08,
                    'rgba': [0.9, 0.4, 0.2, 1.0],
                },
            },
        )
        sim.build()
        for _ in range(120):
            sim.step()

        cloth_poses = sim.get_body_link_poses(cloth_id)
        soft_poses = sim.get_body_link_poses(soft_id)
        assert len(cloth_poses) == 25
        assert len(soft_poses) == 27
        assert all(np.isfinite(p).all() for p in cloth_poses.values())
        assert min(p[2] for p in cloth_poses.values()) < 0.02
        assert len(sim.get_links_info(cloth_id)) == 25
        assert sim.get_links_info(cloth_id)[0]['mesh_path'] == 'primitive:box'
        assert sim.get_links_info(soft_id)[0]['mesh_path'] == 'primitive:sphere'

        # Comment 8: flex contacts against the ground plane appear in get_contacts().
        contacts = sim.get_contacts()
        cloth_contacts = [
            c for c in contacts if 'cloth' in (c['body_a'], c['body_b'])
        ]
        assert len(cloth_contacts) > 0

        # Comment 9 & Round 2: set_body_pose is absolute, idempotent, and centroid-anchored.
        cur_pos, cur_orn = sim.get_body_base_pose(cloth_id)
        before = {k: np.asarray(v[:3], dtype=float) for k, v in cloth_poses.items()}
        # Setting a flex body to its current reported base pose must leave every vertex unmoved.
        sim.set_body_pose(cloth_id, cur_pos, orientation=cur_orn)
        roundtrip = {
            k: np.asarray(v[:3], dtype=float)
            for k, v in sim.get_body_link_poses(cloth_id).items()
        }
        for vname, prev_pos in before.items():
            np.testing.assert_allclose(roundtrip[vname], prev_pos, atol=1e-4)

        shift = np.array([0.25, -0.15, 0.20])
        yaw90_xyzw = (0.0, 0.0, np.sqrt(0.5), np.sqrt(0.5))
        sim.set_body_pose(cloth_id, cur_pos + shift, orientation=yaw90_xyzw)
        after_first = {
            k: np.asarray(v[:3], dtype=float)
            for k, v in sim.get_body_link_poses(cloth_id).items()
        }
        # Calling set_body_pose again with the exact same pose must be idempotent.
        sim.set_body_pose(cloth_id, cur_pos + shift, orientation=yaw90_xyzw)
        after = {
            k: np.asarray(v[:3], dtype=float)
            for k, v in sim.get_body_link_poses(cloth_id).items()
        }
        for vname, p1 in after_first.items():
            np.testing.assert_allclose(after[vname], p1, atol=1e-4)

        # Comment 10: runtime rebuild via remove_body preserves flex vertex state.
        sim.remove_body(soft_id)
        restored = {
            k: np.asarray(v[:3], dtype=float)
            for k, v in sim.get_body_link_poses(cloth_id).items()
        }
        for vname, prev_pos in after.items():
            np.testing.assert_allclose(restored[vname], prev_pos, atol=1e-4)

        # World-space translation on a 90-deg spawned flex must move along world X, not Y.
        rot_cloth_id = sim.add_body(
            'rot_cloth',
            '',
            position=(-0.3, 0.0, 0.25),
            orientation=yaw90_xyzw,
            fix_base=False,
            options={
                'mujoco_flexcomp': {
                    'name': 'rot_napkin',
                    'type': 'grid',
                    'count': [3, 3, 1],
                    'spacing': [0.03, 0.03, 0.03],
                    'dim': 2,
                    'radius': 0.003,
                    'mass': 0.05,
                    'damping': 0.05,
                },
            },
        )
        sim.build()
        rot_before = {
            k: np.asarray(v[:3], dtype=float)
            for k, v in sim.get_body_link_poses(rot_cloth_id).items()
        }
        rot_centroid, _ = sim.get_body_base_pose(rot_cloth_id)
        x_shift = np.array([0.20, 0.0, 0.0])
        sim.set_body_pose(rot_cloth_id, rot_centroid + x_shift, orientation=yaw90_xyzw)
        rot_after = {
            k: np.asarray(v[:3], dtype=float)
            for k, v in sim.get_body_link_poses(rot_cloth_id).items()
        }
        for vname, prev_pos in rot_before.items():
            np.testing.assert_allclose(rot_after[vname], prev_pos + x_shift, atol=1e-4)

        # Round 3: reset() restores flex_quat_wxyz so a post-reset 90-deg pose still rotates.
        sim.reset()
        after_reset = {
            k: np.asarray(v[:3], dtype=float)
            for k, v in sim.get_body_link_poses(cloth_id).items()
        }
        reset_centroid, _ = sim.get_body_base_pose(cloth_id)
        sim.set_body_pose(cloth_id, reset_centroid, orientation=yaw90_xyzw)
        after_reset_rot = {
            k: np.asarray(v[:3], dtype=float)
            for k, v in sim.get_body_link_poses(cloth_id).items()
        }
        # Vertex offsets from centroid must be rotated by +90 deg about Z: (dx, dy) -> (-dy, dx).
        for vname, p0 in after_reset.items():
            rel = p0 - reset_centroid
            expected = reset_centroid + np.array([-rel[1], rel[0], rel[2]])
            np.testing.assert_allclose(after_reset_rot[vname], expected, atol=1e-4)
    finally:
        sim.disconnect()


def test_pinned_flex_rejects_set_body_pose() -> None:
    """Flex bodies with pinned vertices reject set_body_pose rather than mutating world body 0."""
    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        pinned_id = sim.add_body(
            'pinned_cloth',
            '',
            position=(0.0, 0.0, 0.2),
            fix_base=False,
            options={
                'mujoco_flexcomp': {
                    'name': 'pinned',
                    'type': 'grid',
                    'count': [3, 3, 1],
                    'spacing': [0.03, 0.03, 0.03],
                    'dim': 2,
                    'radius': 0.003,
                    'mass': 0.05,
                    'pin_indices': [0, 2],
                },
            },
        )
        sim.build()
        with pytest.raises(ValueError, match='pinned vertices'):
            sim.set_body_pose(pinned_id, (0.5, 0.0, 0.2))
        sim.reset()
        assert sim._model is not None
        np.testing.assert_allclose(sim._model.body_pos[0], [0.0, 0.0, 0.0], atol=1e-9)

        # Round 5: update_body_states populates flex states and fix_base anchors vertex 0.
        sim.update_body_states()
        assert len(sim.body_states[pinned_id]) == 9

        fixed_flex = sim.add_body(
            'fixed_cloth',
            '',
            position=(0.5, 0.0, 0.4),
            fix_base=True,
            options={
                'mujoco_flexcomp': {
                    'name': 'fixed_napkin',
                    'type': 'grid',
                    'count': [3, 3, 1],
                    'spacing': [0.03, 0.03, 0.03],
                    'dim': 2,
                    'radius': 0.003,
                    'mass': 0.05,
                },
            },
        )
        sim.build()
        v0_start = np.asarray(sim.get_body_link_poses(fixed_flex)['v_0'][:3], dtype=float)
        for _ in range(60):
            sim.step()
        v0_after = np.asarray(sim.get_body_link_poses(fixed_flex)['v_0'][:3], dtype=float)
        np.testing.assert_allclose(v0_after, v0_start, atol=1e-4)
    finally:
        sim.disconnect()


def test_cable_elasticity_rejects_ball_joint_promotion(tmp_path: Path) -> None:
    """Ball-joint promotion is rejected until full quaternion joint state is supported."""
    urdf_path = tmp_path / 'cable.urdf'
    urdf_path.write_text(
        """<?xml version="1.0"?>
<robot name="mini_cable">
  <link name="seg0">
    <inertial>
      <mass value="0.01"/>
      <inertia ixx="1e-5" ixy="0" ixz="0" iyy="1e-5" iyz="0" izz="1e-5"/>
    </inertial>
  </link>
  <link name="seg1">
    <inertial>
      <mass value="0.01"/>
      <inertia ixx="1e-5" ixy="0" ixz="0" iyy="1e-5" iyz="0" izz="1e-5"/>
    </inertial>
  </link>
  <joint name="cable_0" type="revolute">
    <parent link="seg0"/><child link="seg1"/>
    <origin xyz="0.04 0 0"/><axis xyz="0 1 0"/>
    <limit lower="-1.5" upper="1.5" effort="1.0" velocity="10.0"/>
  </joint>
</robot>
""",
        encoding='utf-8',
    )
    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        sim.add_body(
            'cable',
            str(urdf_path),
            fix_base=True,
            options={'cable_elasticity': {'joint_type': 'ball'}},
        )
        with pytest.raises(ValueError, match="joint_type='ball'"):
            sim.build()
    finally:
        sim.disconnect()
