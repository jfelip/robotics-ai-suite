# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Verify the camera_capture launch description wires parameters cleanly."""

from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path

from launch.actions import DeclareLaunchArgument, OpaqueFunction
import yaml

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
LAUNCH_PATH = PACKAGE_ROOT / 'launch' / 'camera_capture.launch.py'
CONFIG_PATH = PACKAGE_ROOT / 'config' / 'usb_cameras.yaml'


def _load_launch_module():
    spec = spec_from_file_location('camera_capture_launch', LAUNCH_PATH)
    assert spec is not None and spec.loader is not None
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_launch_arguments_and_node_target() -> None:
    """Ensure camera_capture.launch.py exposes the expected arguments."""
    module = _load_launch_module()
    description = module.generate_launch_description()
    declared = {
        entity.name: entity
        for entity in description.entities
        if isinstance(entity, DeclareLaunchArgument)
    }
    assert set(declared) == {'namespace', 'camera_config', 'publish_image_raw'}
    assert any(isinstance(entity, OpaqueFunction) for entity in description.entities)


def test_example_config_uses_camera_shm_socket_dir() -> None:
    """Ensure config/usb_cameras.yaml defines expected USB defaults."""
    data = yaml.safe_load(CONFIG_PATH.read_text(encoding='utf-8'))
    params = data['/**']['ros__parameters']
    assert params['socket_dir'] == '/run/rpp/camera_shm'
    assert params['publish_image_raw'] is True
    assert 'wrist' in params['camera_names']
    assert params['cameras']['wrist']['model'] == 'D405'
    assert params['cameras']['wrist']['enable_depth'] is False
