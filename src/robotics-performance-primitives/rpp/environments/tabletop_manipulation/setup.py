# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'tabletop_manipulation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml', 'README.md']),
        (f'share/{package_name}/config', glob(os.path.join('config', '*.yaml'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Intel Robotics Team',
    maintainer_email='robotics@intel.com',
    description='Generic tabletop Task Props and RppTask plugins for sorting and pick-and-place.',
    license='Apache-2.0',
)
