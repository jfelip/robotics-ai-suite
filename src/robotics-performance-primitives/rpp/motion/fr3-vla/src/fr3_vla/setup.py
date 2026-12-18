# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

from glob import glob
import os

from setuptools import find_packages, setup


PACKAGE_NAME = "fr3_vla"

setup(
    name=PACKAGE_NAME,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            [f"resource/{PACKAGE_NAME}"],
        ),
        (f"share/{PACKAGE_NAME}", ["package.xml"]),
        (os.path.join("share", PACKAGE_NAME, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools", "numpy", "PyYAML"],
    zip_safe=False,
    maintainer="Sebastian Moehrl",
    maintainer_email="smoehrl@intel.com",
    description=(
        "Pi0.5 policy runtime that drives the Franka FR3 arm through the joint impedance "
        "controller and the gripper through the continuous gripper node."
    ),
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "pi05_leader_runtime = fr3_vla.pi05_leader_runtime:main",
        ],
    },
)
