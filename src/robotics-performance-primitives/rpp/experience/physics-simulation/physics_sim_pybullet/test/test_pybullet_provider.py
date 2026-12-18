# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import xml.etree.ElementTree as ET

from physics_sim_pybullet.PhysicsSimulationPyBullet import _materialize_package_meshes


def test_materialize_package_meshes_resolves_file_uri(tmp_path):
    mesh_path = tmp_path / 'mesh.stl'
    mesh_path.write_text('solid test\nendsolid test\n', encoding='utf-8')
    urdf_path = tmp_path / 'robot.urdf'
    urdf_path.write_text(
        '<robot name="test"><link name="base"><visual><geometry>'
        f'<mesh filename="file://{mesh_path}"/>'
        '</geometry></visual></link></robot>',
        encoding='utf-8',
    )

    materialized_path = _materialize_package_meshes(str(urdf_path))

    assert materialized_path != str(urdf_path)
    materialized = ET.parse(materialized_path)  # nosec B314: local robot or scene model file, not untrusted input
    assert materialized.find('.//mesh').get('filename') == str(mesh_path)


def test_materialize_package_meshes_keeps_local_urdf(tmp_path):
    urdf_path = tmp_path / 'robot.urdf'
    urdf_path.write_text(
        '<robot name="test"><link name="base"><visual><geometry>'
        '<box size="1 1 1"/>'
        '</geometry></visual></link></robot>',
        encoding='utf-8',
    )

    assert _materialize_package_meshes(str(urdf_path)) == str(urdf_path)