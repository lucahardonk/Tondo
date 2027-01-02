import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    description_share = get_package_share_directory('tondo_description')
    kinect_launch = PathJoinSubstitution([
        FindPackageShare('tondo_kinect_v1'), 'launch', 'kinect_v1.launch.py',
    ])
    lidar_device = LaunchConfiguration('lidar_device')
    odrive_device = LaunchConfiguration('odrive_device')
    joystick_device = LaunchConfiguration('joystick_device')
    kinect_device_index = LaunchConfiguration('kinect_device_index')
    enable_kinect = LaunchConfiguration('enable_kinect')
    enable_rviz = LaunchConfiguration('enable_rviz')
    wheel_radius = LaunchConfiguration('wheel_radius')
    wheel_separation = LaunchConfiguration('wheel_separation')
    counts_per_rev = LaunchConfiguration('counts_per_rev')
    max_wheel_velocity = LaunchConfiguration('max_wheel_velocity')

    return LaunchDescription([
        DeclareLaunchArgument('lidar_device', default_value='/dev/tondo_lidar'),
        DeclareLaunchArgument('odrive_device', default_value='/dev/tondo_odrive'),
        DeclareLaunchArgument(
            'joystick_device', default_value='/dev/input/tondo_joystick'
        ),
        DeclareLaunchArgument('kinect_device_index', default_value='0'),
        DeclareLaunchArgument('enable_kinect', default_value='false'),
        DeclareLaunchArgument('enable_rviz', default_value='false'),
        DeclareLaunchArgument('wheel_radius', default_value='0.1155'),
        DeclareLaunchArgument('wheel_separation', default_value='0.41'),
        # ODrive firmware 0.5.x reports turns: 1 turn per revolution.
        DeclareLaunchArgument('counts_per_rev', default_value='1.0'),
        DeclareLaunchArgument('max_wheel_velocity', default_value='5.0'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(description_share, 'launch', 'display.launch.py')
            ),
            launch_arguments={'enable_rviz': enable_rviz}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('joystick_pkg'),
                    'launch', 'joystick_launch.py'
                )
            ),
            launch_arguments={'joystick_device': joystick_device}.items(),
        ),
        Node(
            package='diff_drive_bridge', executable='diff_drive_bridge',
            name='diff_drive_bridge', output='screen',
            parameters=[{
                'wheel_radius': wheel_radius,
                'wheel_separation': wheel_separation,
                'odom_frame_id': 'odom',
                'base_frame_id': 'base_footprint',
                'command_timeout': 0.5,
                'base_offset_x': 0.0,
                'rate': 50.0,
                'command_publish_rate': 20.0,
            }],
        ),
        Node(
            package='odrive_pkg', executable='odrive_vel_control_node',
            name='odrive_velocity_controller', output='screen',
            parameters=[{
                'device': odrive_device,
                'wheel_radius': wheel_radius,
                'counts_per_rev': counts_per_rev,
                'max_wheel_velocity': max_wheel_velocity,
                'left_wheel/direction': 1.0,
                'right_wheel/direction': 1.0,
            }],
        ),
        Node(
            package='rplidar_ros', executable='rplidar_publish_node',
            name='rplidar_publisher', output='screen',
            parameters=[{
                'serial_port': lidar_device,
                'frame_id': 'lidar_link',
                'angle_compensate': True,
            }],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(kinect_launch),
            launch_arguments={'device_index': kinect_device_index}.items(),
            condition=IfCondition(enable_kinect),
        ),
        Node(
            package='tondo_bringup', executable='twist_mux_node',
            name='twist_mux', output='screen',
            parameters=[{
                'joy_topic': '/cmd_vel/joy',
                'nav_topic': '/cmd_vel/nav',
                'output_topic': '/diff_drive_controller/cmd_vel',
                'enable_topic': '/teleop/enable',
                'panic_topic': '/teleop/panic',
                'timeout': 0.5,
                'rate': 20.0,
            }],
        ),
    ])
