from setuptools import find_packages, setup

package_name = 'tondo_collision_detect'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Luca Hardonk',
    maintainer_email='luca@example.com',
    description='Read-only IMU collision detection for Tondo.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'collision_detect = tondo_collision_detect.collision_node:main',
    ]},
)
