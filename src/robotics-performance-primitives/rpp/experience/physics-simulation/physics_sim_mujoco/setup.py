# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

from setuptools import find_packages, setup

package_name = 'physics_sim_mujoco'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=[
        'setuptools',
        'numpy>=1.26',
        'mujoco-core==4.0.1',
        'pycollada',
        'trimesh',
    ],
    zip_safe=True,
    extras_require={'test': ['pytest']},
    entry_points={
        'physics_sim.providers': [
            'mujoco = physics_sim_mujoco.provider:PhysicsSimulationMujoco',
        ],
    },
)
