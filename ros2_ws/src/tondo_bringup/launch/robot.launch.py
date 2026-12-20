"""Modular bringup for Tondo: description + drive, with optional sensors.

Hardware facts (kept in sync with diff_drive_bridge / odrive_pkg):
  wheel_separation = 0.41, wheel_radius = 0.122, rotation_offset_x = 0.165
  left_wheel/encoder/multiplier = 0.77, right_wheel/encoder/multiplier = 0.77
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import FindPackageShare, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():

    use_sim_time = LaunchConfiguration('use_sim_time')

    declared_args = [
        DeclareLaunchArgument(
            name='use_sim_time',
            default_value='false',
            description='Use simulation clock instead of system clock'
        ),
        DeclareLaunchArgument(
            name='enable_odrive',
            default_value='true',
            description='Start the ODrive velocity control node'
        ),
        DeclareLaunchArgument(
            name='enable_joystick',
            default_value='true',
            description='Start the teleop joystick node'
        ),
        DeclareLaunchArgument(
            name='enable_lidar',
            default_value='true',
            description='Start the RPLIDAR driver'
        ),
        DeclareLaunchArgument(
            name='enable_kinect',
            default_value='false',
            description='Start the Kinect v1 driver (Module 3)'
        ),
    ]

    # Always on: URDF/TF tree and the differential drive bridge.
    description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('tondo_description'), 'launch', 'display.launch.py'
            ])
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    diff_drive_bridge_node = Node(
        package='diff_drive_bridge',
        executable='diff_drive_bridge',
        name='diff_drive_bridge',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    odrive_node = Node(
        package='odrive_pkg',
        executable='odrive_vel_control_node',
        name='odrive_vel_control_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('enable_odrive'))
    )

    joystick_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('joystick_pkg'), 'launch', 'joystick_launch.py'
            ])
        ),
        condition=IfCondition(LaunchConfiguration('enable_joystick'))
    )

    rplidar_node = Node(
        package='rplidar_ros',
        executable='rplidar_composition',
        name='rplidar_composition',
        output='screen',
        parameters=[{
            'serial_port': '/dev/rplidar',
            'frame_id': 'lidar_link',
            'angle_compensate': True,
            'scan_mode': 'Standard',
            'use_sim_time': use_sim_time,
        }],
        condition=IfCondition(LaunchConfiguration('enable_lidar'))
    )

    kinect_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('tondo_kinect_v1'), 'launch', 'kinect_v1.launch.py'
            ])
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(LaunchConfiguration('enable_kinect'))
    )

    return LaunchDescription(
        declared_args + [
            description_launch,
            diff_drive_bridge_node,
            odrive_node,
            joystick_launch,
            rplidar_node,
            kinect_launch,
        ]
    )
