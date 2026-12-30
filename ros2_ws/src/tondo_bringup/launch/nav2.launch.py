"""Nav2 navigation bringup for Tondo, reusing the nav2_bringup launch with our params."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap


def generate_launch_description():

    use_sim_time = LaunchConfiguration('use_sim_time')

    nav2_params = LaunchConfiguration('nav2_params_file')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    declared_args = [
        DeclareLaunchArgument(
            name='use_sim_time',
            default_value='false',
            description='Use simulation clock instead of system clock'
        ),
        DeclareLaunchArgument(
            name='nav2_params_file',
            default_value=os.path.join(
                get_package_share_directory('tondo_bringup'), 'config', 'nav2_params.yaml'
            ),
            description='Full path to the Nav2 parameters file'
        ),
    ]

    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': nav2_params,
        }.items()
    )

    # Keep autonomous commands away from the bridge's direct input.
    remaps = [
        SetRemap(src='/cmd_vel', dst='/cmd_vel/nav'),
        SetRemap(src='/cmd_vel_unstamped', dst='/cmd_vel_unstamped/nav'),
    ]
    return LaunchDescription(declared_args + remaps + [navigation_launch])
