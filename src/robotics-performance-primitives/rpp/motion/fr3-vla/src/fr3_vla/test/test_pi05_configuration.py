# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import tempfile
import unittest
from pathlib import Path

import yaml

from fr3_vla.pi05_configuration import parse_runtime_args


class AutoCompletionConfigurationTest(unittest.TestCase):
    def test_deployment_default_and_explicit_values(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "runtime.yaml").touch()
            (root / "model").mkdir()
            config = root / "deployment.yaml"
            data = {
                "schema_version": 1,
                "runtime_config": "runtime.yaml",
                "model": "model",
                "task": "pick and place",
                "device": "GPU",
            }
            for value, expected in ((None, True), (True, True), (False, False)):
                with self.subTest(value=value):
                    if value is not None:
                        data["auto_complete"] = value
                    config.write_text(yaml.safe_dump(data), encoding="utf-8")
                    args = parse_runtime_args(["--deployment-config", str(config)])
                    self.assertIs(args.auto_complete, expected)

    def test_legacy_cli_default_and_explicit_values(self):
        base = ["--model", "/model", "--task", "pick and place", "--config", "/runtime.yaml"]
        for flag, expected in (([], True), (["--auto-complete"], True),
                               (["--no-auto-complete"], False)):
            with self.subTest(flag=flag):
                self.assertIs(parse_runtime_args(base + flag).auto_complete, expected)

    def test_deployment_config_accepts_stripped_ros_args(self):
        try:
            from rclpy.utilities import remove_ros_args
        except ImportError:
            self.skipTest("rclpy not available")
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "runtime.yaml").touch()
            (root / "model").mkdir()
            config = root / "deployment.yaml"
            config.write_text(yaml.safe_dump({
                "schema_version": 1,
                "runtime_config": "runtime.yaml",
                "model": "model",
                "task": "pick and place",
                "device": "GPU",
            }), encoding="utf-8")
            raw_argv = [
                "pi05_leader_runtime", "--deployment-config", str(config),
                "--ros-args", "-p", "use_sim_time:=true",
            ]
            args = parse_runtime_args(remove_ros_args(raw_argv)[1:])
            self.assertEqual(args.deployment_config, config)


if __name__ == "__main__":
    unittest.main()
