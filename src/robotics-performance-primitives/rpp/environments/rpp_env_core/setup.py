# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

from setuptools import find_packages, setup

package_name = 'rpp_env_core'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Javier Felip Leon',
    maintainer_email='javier.felip.leon@intel.com',
    description='Core Task plugin interface and ROS 2 task runner for RPP Environments.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'rpp_task_runner = rpp_env_core.task_runner_node:main',
        ],
    },
)
