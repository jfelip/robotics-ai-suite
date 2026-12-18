# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

from physics_sim_py.scene_config import load_scene_config


def test_includes_merge_bodies_and_override_other_values(tmp_path):
    (tmp_path / "platform.yaml").write_text(
        """robot_name: panda
bodies:
  - name: ${robot_name}
camera:
  pos: [0, 0, 1]
""",
        encoding="utf-8",
    )
    scene_file = tmp_path / "objects.yaml"
    scene_file.write_text(
        """include: platform.yaml
bodies:
  - name: cube
camera:
  pos: [1, 2, 3]
""",
        encoding="utf-8",
    )

    scene = load_scene_config(str(scene_file))

    assert [body["name"] for body in scene["bodies"]] == ["panda", "cube"]
    assert scene["camera"]["pos"] == [1, 2, 3]


def test_include_lists_preserve_body_order(tmp_path):
    (tmp_path / "first.yaml").write_text(
        "bodies:\n  - name: first\n",
        encoding="utf-8",
    )
    (tmp_path / "second.yaml").write_text(
        "bodies:\n  - name: second\n",
        encoding="utf-8",
    )
    scene_file = tmp_path / "scene.yaml"
    scene_file.write_text(
        """include:
  - first.yaml
  - second.yaml
bodies:
  - name: local
""",
        encoding="utf-8",
    )

    scene = load_scene_config(str(scene_file))

    assert [body["name"] for body in scene["bodies"]] == ["first", "second", "local"]
