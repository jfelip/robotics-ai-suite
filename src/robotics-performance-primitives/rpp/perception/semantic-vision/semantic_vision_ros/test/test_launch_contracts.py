# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Launch contract tests for semantic_vision_ros."""

import importlib.util
from pathlib import Path
import unittest


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
PERCEPTION_LAUNCH = PACKAGE_ROOT / 'launch' / 'semantic_perception.launch.py'
INFER_LAUNCH = PACKAGE_ROOT / 'launch' / 'vision_infer.launch.py'
RVIZ_CONFIG = (
    PACKAGE_ROOT / 'config' / 'multiview_semantic_surflet_fusion.rviz'
)


def _load_module(path: Path, name: str):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


class SemanticVisionLaunchContractTest(unittest.TestCase):
    """Verify launch arguments, camera parsing, and robot-neutral defaults."""

    def test_semantic_perception_launch_defaults_are_robot_neutral(self):
        """Ensure semantic_perception.launch.py uses robot-neutral defaults."""
        module = _load_module(PERCEPTION_LAUNCH, 'semantic_perception_launch')
        description = module.generate_launch_description()
        declared = {
            entity.name: entity.default_value
            for entity in description.entities
            if entity.__class__.__name__ == 'DeclareLaunchArgument'
        }
        self.assertIn('base_frame_id', declared)
        self.assertEqual(declared['base_frame_id'][0].text, 'base_link')
        self.assertEqual(declared['enable_visualizer'][0].text, 'false')
        self.assertEqual(declared['rviz'][0].text, 'false')
        self.assertIn('camera_names', declared)
        self.assertIn('image_transport', declared)
        self.assertIn('depth_image_transport', declared)
        self.assertIn('depth_stream', declared)

    def test_camera_name_parser_supports_any_valid_n_camera_list(self):
        """Ensure camera_names validation accepts N cameras and rejects bad input."""
        module = _load_module(PERCEPTION_LAUNCH, 'semantic_perception_launch')
        self.assertEqual(
            module.parse_camera_names('front_yn,back_yn,back_yp'),
            ['front_yn', 'back_yn', 'back_yp'],
        )
        self.assertEqual(
            module.parse_camera_names('cam_0,cam_1,cam_2,cam_3'),
            ['cam_0', 'cam_1', 'cam_2', 'cam_3'],
        )
        with self.assertRaises(ValueError):
            module.parse_camera_names('')
        with self.assertRaises(ValueError):
            module.parse_camera_names('cam_a,cam_a')
        with self.assertRaises(ValueError):
            module.parse_camera_names('BadCamera')

    def test_vision_infer_launch_uses_semantic_vision_ros_package(self):
        """Ensure vision_infer.launch.py references semantic_vision_ros."""
        text = INFER_LAUNCH.read_text(encoding='utf-8')
        self.assertIn("package='semantic_vision_ros'", text)
        self.assertNotIn('semantic_vision_infer_pkg', text)
        self.assertNotIn('panda_umi', text)

    def test_rviz_config_exists_and_references_fusion_markers(self):
        """Ensure the generic multiview RViz configuration is present."""
        self.assertTrue(RVIZ_CONFIG.is_file())
        text = RVIZ_CONFIG.read_text(encoding='utf-8')
        self.assertIn('/multiview_semantic_surflet_fusion/', text)


if __name__ == '__main__':
    unittest.main()
