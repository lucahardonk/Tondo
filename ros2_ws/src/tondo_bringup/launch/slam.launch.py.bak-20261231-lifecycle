"""SLAM Toolbox (async) mapping bringup for Tondo."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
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

    slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            slam_config,
            {'use_sim_time': use_sim_time},
        ]
    )

    return LaunchDescription(declared_args + [slam_toolbox_node])
