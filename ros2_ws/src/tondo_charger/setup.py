from setuptools import find_packages, setup

package_name = 'tondo_charger'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='ROS 2 node that reads the Tondo charger monitor (Arduino) over serial.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'tondo_charger_node = tondo_charger.charger_node:main',
        ],
    },
)
