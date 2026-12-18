# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Regression checks for the dependency-light physics_sim core."""

from pathlib import Path
import xml.etree.ElementTree as ET


CORE_FILES = (
    "physics_sim_py/GenericPhysicsSimulation.py",
    "physics_sim_py/PhysicsSimulation.py",
    "physics_sim_py/provider_loader.py",
    "physics_sim_py/urdf_utils.py",
    "physics_sim_py/BodySpawner.py",
    "physics_sim_py/scene_config.py",
)
FORBIDDEN_IMPORTS = (
    "import pybullet",
    "from pybullet",
    "import mujoco",
    "from mujoco",
    "import genesis",
    "from genesis",
    "import sapien",
    "from sapien",
    "import gz",
    "from gz",
)


def test_core_runtime_has_no_simulator_sdk_imports():
    """Core runtime modules must not import simulator SDKs directly."""
    package_root = Path(__file__).parents[1]
    for relative_path in CORE_FILES:
        source = (package_root / relative_path).read_text(encoding="utf-8")
        assert not any(token in source for token in FORBIDDEN_IMPORTS), relative_path


def test_core_does_not_depend_on_a_specific_viewer():
    """The core needs only neutral interfaces, not the viewer implementation."""
    package_root = Path(__file__).parents[1]
    manifest = ET.parse(package_root / "package.xml").getroot()  # nosec B314
    dependencies = {element.text for element in manifest if element.tag.endswith("depend")}
    assert "physics_sim_interfaces" in dependencies
    assert "physics_sim_view" not in dependencies
    for relative_path in CORE_FILES:
        source = (package_root / relative_path).read_text(encoding="utf-8")
        assert "physics_sim_view" not in source, relative_path
        assert "psv_core" not in source, relative_path
