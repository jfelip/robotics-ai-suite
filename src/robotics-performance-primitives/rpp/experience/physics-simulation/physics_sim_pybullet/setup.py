from setuptools import find_packages, setup

package_name = 'physics_sim_pybullet'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=[
        'setuptools',
        'numpy>=1.26',
        'pybullet==3.2.7',
        'transforms3d',
        'pillow',
        'matplotlib>=3.9',
    ],
    zip_safe=True,
    extras_require={'test': ['pytest']},
    entry_points={
        'physics_sim.providers': [
            'pybullet = physics_sim_pybullet.provider:PhysicsSimulationPyBullet',
        ],
    },
)
