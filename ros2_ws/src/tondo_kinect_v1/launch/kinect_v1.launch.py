#!/usr/bin/env python3
"""Launch the Microsoft Kinect v1 driver and its 4-mic DOA node.

Both nodes read the packaged ``config/kinect_v1.yaml`` (a ``/**:`` wildcard
file, so one YAML configures both). The ``enable_*`` launch arguments are
applied *after* the YAML file so they always win: launch_ros merges the
parameter sources in list order, last one writing.
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import Shutdown, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE_NAME = 'tondo_kinect_v1'


def generate_launch_description() -> LaunchDescription:
    default_params_file = os.path.join(
        get_package_share_directory(PACKAGE_NAME),
        'config',
        'kinect_v1.yaml',
    )

    params_file = LaunchConfiguration('params_file')
    device_index = LaunchConfiguration('device_index')
    enable_rgb = LaunchConfiguration('enable_rgb')
    enable_depth = LaunchConfiguration('enable_depth')
    enable_tilt_led = LaunchConfiguration('enable_tilt_led')
    enable_audio_doa = LaunchConfiguration('enable_audio_doa')

    declared_arguments = [
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params_file,
            description='Path to the Kinect v1 parameter YAML file.',
        ),
        DeclareLaunchArgument(
            'device_index',
            default_value='0',
            description='libfreenect device index (USB interface order).',
        ),
        DeclareLaunchArgument(
            'enable_rgb',
            default_value='true',
            description='Publish the RGB image and camera_info topics.',
        ),
        DeclareLaunchArgument(
            'enable_depth',
            default_value='true',
            description='Publish the depth image and camera_info topics.',
        ),
        DeclareLaunchArgument(
            'enable_tilt_led',
            default_value='true',
            description='Subscribe to the tilt motor and LED ring commands.',
        ),
        DeclareLaunchArgument(
            'enable_audio_doa',
            default_value='true',
            description='Start the 4-mic GCC-PHAT direction-of-arrival node.',
        ),
    ]

    kinect_v1_node = Node(
        package=PACKAGE_NAME,
        executable='kinect_v1_node',
        on_exit=Shutdown(),
        name='kinect_v1_node',
        output='screen',
        emulate_tty=True,
        parameters=[
            params_file,
            {
                'device_index': device_index,
                'enable_rgb': enable_rgb,
                'enable_depth': enable_depth,
                'enable_tilt_led': enable_tilt_led,
            },
        ],
    )

    kinect_audio_doa_node = Node(
        package=PACKAGE_NAME,
        executable='kinect_audio_doa_node',
        name='kinect_audio_doa_node',
        output='screen',
        emulate_tty=True,
        parameters=[params_file],
        condition=IfCondition(enable_audio_doa),
    )

    return LaunchDescription(
        declared_arguments + [kinect_v1_node, kinect_audio_doa_node]
    )
