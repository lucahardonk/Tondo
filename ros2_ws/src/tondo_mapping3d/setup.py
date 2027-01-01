from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'tondo_mapping3d'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'numpy', 'PyYAML'],
    zip_safe=True,
    maintainer='Tondo Team',
    maintainer_email='tondo@tondo.local',
    description='Mappatura 3D con Kinect e tilt automatico (ROS 2 Jazzy).',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'map3d = tondo_mapping3d.map3d_node:main',
            'map3d_tour = tondo_mapping3d.map3d_tour_node:main',
        ],
    },
)
