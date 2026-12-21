import glob
import os

from setuptools import setup

package_name = 'tondo_kinect_v1'

setup(
    name=package_name,
    version='3.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config',
         glob.glob(os.path.join('config', '*.yaml'))),
        ('share/' + package_name + '/launch',
         glob.glob(os.path.join('launch', '*.launch.py'))),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='Tondo Team',
    maintainer_email='tondo@tondo.local',
    description=('Kinect v1 RGB-D streaming, tilt/LED control and 4-mic '
                 'GCC-PHAT direction of arrival for Tondo v3.'),
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'kinect_v1_node = tondo_kinect_v1.kinect_v1_node:main',
            'kinect_audio_doa_node = tondo_kinect_v1.kinect_audio_doa_node:main',
        ],
    },
)
