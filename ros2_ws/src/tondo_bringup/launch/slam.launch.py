"""SLAM Toolbox (async) mapping bringup for Tondo."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    use_sim_time = LaunchConfiguration('use_sim_time')

    slam_config = os.path.join(
        get_package_share_directory('tondo_bringup'), 'config', 'slam_toolbox.yaml'
    )

    declared_args = [
        DeclareLaunchArgument(
            name='use_sim_time',
            default_value='false',
            description='Use simulation clock instead of system clock'
        ),
    ]

    # Jazzy slam_toolbox is a lifecycle node: reuse its own launch so it is
    # configured and activated automatically (autostart).
    slam_toolbox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('slam_toolbox'), 'launch',
            'online_async_launch.py')),
        launch_arguments={
            'slam_params_file': slam_config,
            'use_sim_time': use_sim_time,
            'autostart': 'true',
        }.items(),
    )

    return LaunchDescription(declared_args + [slam_toolbox_launch])
