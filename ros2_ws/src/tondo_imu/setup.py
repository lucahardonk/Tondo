from setuptools import find_packages, setup

package_name = 'tondo_imu'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Luca Hardonk',
    maintainer_email='luca@example.com',
    description='ROS 2 Jazzy driver for the Yahboom 10-axis IMU module on Tondo.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ybimu_driver = tondo_imu.imu_node:main',
        ],
    },
)
