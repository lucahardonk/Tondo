import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'tondo_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*.py'))),
        (os.path.join('share', package_name, 'behavior_trees'),
            glob(os.path.join('behavior_trees', '*.xml'))),
        (os.path.join('share', package_name, 'config'),
            glob(os.path.join('config', '*.yaml'))),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='ubuquanta',
    maintainer_email='ubuquanta@todo.todo',
    description='Modular bringup plus SLAM Toolbox and Nav2 configuration for Tondo.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'twist_mux_node = tondo_bringup.twist_mux_node:main',
            'scan_min_range_node = tondo_bringup.scan_min_range_node:main',
        ],
    },
)
