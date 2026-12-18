"""Setuptools entry point for the ROS 2 ament_python package."""

from glob import glob
import os

from setuptools import find_packages, setup

PACKAGE_NAME = "action_chunk_executor"

setup(
    name=PACKAGE_NAME,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            [f"resource/{PACKAGE_NAME}"],
        ),
        (f"share/{PACKAGE_NAME}", ["package.xml", "README.md"]),
        (
            os.path.join("share", PACKAGE_NAME, "launch"),
            glob("launch/*.launch.py"),
        ),
        (
            os.path.join("share", PACKAGE_NAME, "config"),
            glob("config/*.yaml"),
        ),
    ],
    install_requires=["setuptools", "numpy"],
    tests_require=["pytest"],
    zip_safe=False,
    maintainer="Javier Felip Leon",
    maintainer_email="javier.felip.leon@intel.com",
    description=(
        "Timestamp-aligned executor of policy action chunks with gripper commands, "
        "ros2_control controller switching and RViz trajectory markers."
    ),
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "action_chunk_executor_node = "
            "action_chunk_executor.action_chunk_executor_node:main",
        ],
    },
)
