# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Unit tests for Environment manifest loading and Scene composition."""

import importlib.util
from pathlib import Path
from typing import Dict

import pytest


def _load_env_config_module():
    module_path = (
        Path(__file__).parents[1] / 'launch' / 'include' / 'environment_config.py'
    )
    spec = importlib.util.spec_from_file_location('test_env_config_mod', str(module_path))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


env_config = _load_env_config_module()


def _make_resolver(mapping: Dict[str, Path]):
    def _resolve(pkg_name: str) -> str:
        if pkg_name not in mapping:
            raise KeyError(pkg_name)
        return str(mapping[pkg_name])

    return _resolve


def test_compose_multi_robot_free_placement_and_task_props(tmp_path: Path) -> None:
    """Composes a Cell, two freely placed Robots, and Task Props into one Scene."""
    cell_pkg = tmp_path / 'aic_cell'
    robot_pkg = tmp_path / 'ur5e_cfg'
    task_pkg = tmp_path / 'aic_task'
    for pkg in (cell_pkg, robot_pkg, task_pkg):
        (pkg / 'config').mkdir(parents=True)

    (cell_pkg / 'config' / 'cell.yaml').write_text(
        'bodies:\n  - name: worktable\n    fixed: true\n    agent: false\n',
        encoding='utf-8',
    )
    (robot_pkg / 'config' / 'robot_scene.yaml').write_text(
        'robot_name: ur5e\n'
        'bodies:\n'
        '  - name: "${robot_name}"\n'
        '    urdf: "ur5e_cfg/urdf/ur5e_sim.urdf"\n'
        '    pos: [0.0, 0.0, 0.0]\n'
        '    rot: [0.0, 0.0, 0.0, 1.0]\n'
        '    fixed: true\n'
        '    agent: true\n'
        '    joint_values: [0.0, -1.57, 1.57, 0.0, 0.0, 0.0]\n',
        encoding='utf-8',
    )
    (task_pkg / 'config' / 'props.yaml').write_text(
        'bodies:\n  - name: task_board\n    fixed: true\n    agent: false\n',
        encoding='utf-8',
    )

    manifest_path = tmp_path / 'dual_env.yaml'
    manifest_path.write_text(
        'name: dual_arm_aic\n'
        'simulation:\n'
        '  engine: mujoco\n'
        'cell:\n'
        '  scene: aic_cell/config/cell.yaml\n'
        'task_props:\n'
        '  scene: aic_task/config/props.yaml\n'
        'robots:\n'
        '  - name: left_ur5e\n'
        '    config_pkg: ur5e_cfg\n'
        '    scene: ur5e_cfg/config/robot_scene.yaml\n'
        '    pos: [-0.4, 0.2, 0.0]\n'
        '    rot: [0.0, 0.0, 0.0, 1.0]\n'
        '    fixed: true\n'
        '  - name: mobile_helper\n'
        '    config_pkg: ur5e_cfg\n'
        '    scene: ur5e_cfg/config/robot_scene.yaml\n'
        '    pos: [0.8, -0.5, 0.0]\n'
        '    rot: [0.0, 0.0, 0.7071, 0.7071]\n'
        '    fixed: false\n'
        '    joint_values: [0.1, -1.0, 1.0, 0.0, 0.0, 0.0]\n',
        encoding='utf-8',
    )

    resolver = _make_resolver({
        'aic_cell': cell_pkg,
        'ur5e_cfg': robot_pkg,
        'aic_task': task_pkg,
    })
    manifest = env_config.load_environment_manifest(
        str(manifest_path),
        overrides={'engine': 'pybullet'},
        package_resolver=resolver,
    )
    assert manifest['simulation']['engine'] == 'pybullet'

    scene = env_config.compose_environment_scene(manifest, package_resolver=resolver)
    names = [body['name'] for body in scene['bodies']]
    assert names == ['worktable', 'left_ur5e', 'mobile_helper', 'task_board']

    left = scene['bodies'][1]
    mobile = scene['bodies'][2]
    assert left['pos'] == [-0.4, 0.2, 0.0]
    assert left['fixed'] is True
    assert left['frame_prefix'] == 'left_ur5e_'
    assert mobile['pos'] == [0.8, -0.5, 0.0]
    assert mobile['fixed'] is False
    assert mobile['joint_values'] == [0.1, -1.0, 1.0, 0.0, 0.0, 0.0]


def test_duplicate_robot_names_rejected(tmp_path: Path) -> None:
    """Two robots sharing the same name fail validation immediately."""
    manifest_path = tmp_path / 'dup.yaml'
    manifest_path.write_text(
        'robots:\n'
        '  - name: arm\n    config_pkg: pkg_a\n'
        '  - name: arm\n    config_pkg: pkg_b\n',
        encoding='utf-8',
    )
    with pytest.raises(ValueError, match='Duplicate robot name'):
        env_config.load_environment_manifest(str(manifest_path))


def test_parse_vector_override_supports_csv_and_json() -> None:
    """CLI vector overrides accept both comma-separated and JSON lists."""
    assert env_config.parse_vector_override('0.1, -0.2, 0.3', 3, 'pos') == [0.1, -0.2, 0.3]
    assert env_config.parse_vector_override('[0, 0, 0, 1]', 4, 'rot') == [0.0, 0.0, 0.0, 1.0]
    with pytest.raises(ValueError, match='must contain 3 numbers'):
        env_config.parse_vector_override('1.0, 2.0', 3, 'pos')


def test_single_robot_overrides_apply_without_robot_config_pkg(tmp_path: Path) -> None:
    """Placement and name overrides apply to a single-robot manifest without robot_config_pkg."""
    manifest_path = tmp_path / 'single.yaml'
    manifest_path.write_text(
        'name: ref_env\n'
        'robots:\n'
        '  - name: panda_umi\n'
        '    tf_prefix: panda_umi_\n'
        '    config_pkg: panda_umi_description\n'
        '    config_file: robot_only_params.yaml\n'
        '    pos: [0.0, 0.0, 0.0]\n'
        '    fixed: true\n',
        encoding='utf-8',
    )
    manifest = env_config.load_environment_manifest(
        str(manifest_path),
        overrides={
            'robot_name': 'left_panda',
            'robot_pos': [0.1, -0.2, 0.05],
            'robot_fixed': False,
        },
    )
    robot = manifest['robots'][0]
    assert robot['name'] == 'left_panda'
    assert robot['tf_prefix'] == 'left_panda_'
    assert robot['config_pkg'] == 'panda_umi_description'
    assert robot['config_file'] == 'robot_only_params.yaml'
    assert robot['pos'] == [0.1, -0.2, 0.05]
    assert robot['fixed'] is False

    multi_path = tmp_path / 'multi.yaml'
    multi_path.write_text(
        'robots:\n'
        '  - name: r1\n    config_pkg: pkg_a\n'
        '  - name: r2\n    config_pkg: pkg_b\n',
        encoding='utf-8',
    )
    with pytest.raises(ValueError, match='single-robot manifest'):
        env_config.load_environment_manifest(
            str(multi_path),
            overrides={'robot_pos': [0.1, 0.0, 0.0]},
        )


def test_compute_root_link_pose_accounts_for_inertial_offset() -> None:
    """Mount TF derives world->root_link from world->root_COM via inverse inertial origin."""
    import importlib.util
    import math

    launch_path = Path(__file__).resolve().parents[1] / 'launch' / 'environment.launch.py'
    spec = importlib.util.spec_from_file_location('env_launch_mod', launch_path)
    mod = importlib.util.module_from_spec(spec)
    assert spec is not None and spec.loader is not None
    spec.loader.exec_module(mod)

    urdf_xml = (
        '<robot name="r"><link name="base">'
        '<inertial><origin xyz="0.1 0.0 0.2" rpy="0 0 1.5707963267948966"/>'
        '<mass value="1.0"/></inertial></link></robot>'
    )
    # COM at (1.0, 2.0, 0.5) with yaw +90 deg => link has identity rot and pos (0.9, 2.0, 0.3).
    yaw90 = (0.0, 0.0, math.sin(math.pi / 4.0), math.cos(math.pi / 4.0))
    pos, rot = mod._compute_root_link_pose(urdf_xml, 'base', (1.0, 2.0, 0.5), yaw90)
    assert pos == pytest.approx((0.9, 2.0, 0.3), abs=1e-6)
    assert rot == pytest.approx((0.0, 0.0, 0.0, 1.0), abs=1e-6)


def test_compose_multi_robot_disambiguates_camera_sensor_names(tmp_path: Path) -> None:
    """Multi-robot composition namespaces camera sensor names while single-robot keeps them."""
    robot_scene = tmp_path / 'panda_scene.yaml'
    robot_scene.write_text(
        'robot_name: panda_umi\n'
        'tf_prefix: panda_umi_\n'
        'bodies:\n'
        '  - name: "${robot_name}"\n'
        '    urdf: panda_umi.urdf\n'
        '    pos: [0.0, 0.0, 0.0]\n'
        '    rot: [0.0, 0.0, 0.0, 1.0]\n'
        '    fixed: true\n'
        '    agent: true\n'
        '    sensors:\n'
        '      - name: d405/d405\n'
        '        type: camera\n'
        '        frame_id: "${tf_prefix}d405_color_optical_frame"\n',
        encoding='utf-8',
    )
    single_manifest = tmp_path / 'single.yaml'
    single_manifest.write_text(
        'robots:\n'
        '  - name: panda_umi\n'
        '    config_pkg: panda_umi_description\n'
        f'    scene: {robot_scene}\n',
        encoding='utf-8',
    )
    single_scene = env_config.compose_environment_scene(
        env_config.load_environment_manifest(str(single_manifest))
    )
    assert single_scene['bodies'][0]['sensors'][0]['name'] == 'd405/d405'

    dual_manifest = tmp_path / 'dual.yaml'
    dual_manifest.write_text(
        'robots:\n'
        '  - name: left_panda\n'
        '    config_pkg: panda_umi_description\n'
        f'    scene: {robot_scene}\n'
        '  - name: right_panda\n'
        '    config_pkg: panda_umi_description\n'
        f'    scene: {robot_scene}\n',
        encoding='utf-8',
    )
    dual_scene = env_config.compose_environment_scene(
        env_config.load_environment_manifest(str(dual_manifest))
    )
    cam_names = [b['sensors'][0]['name'] for b in dual_scene['bodies']]
    assert cam_names == ['left_panda/d405/d405', 'right_panda/d405/d405']
