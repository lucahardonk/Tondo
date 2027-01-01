from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    joystick_device = LaunchConfiguration('joystick_device')
    deadman_button = LaunchConfiguration('deadman_button')
    scale_linear = LaunchConfiguration('scale_linear')
    scale_angular = LaunchConfiguration('scale_angular')

    return LaunchDescription([
        DeclareLaunchArgument(
            'joystick_device', default_value='/dev/input/tondo_joystick',
            description='Stable joystick device symlink',
        ),
        DeclareLaunchArgument('deadman_button', default_value='5'),
        DeclareLaunchArgument('scale_linear', default_value='1.0'),
        DeclareLaunchArgument('scale_angular', default_value='1.5'),
        Node(
            package='joy', executable='joy_node', name='joy_node',
            # Jazzy joy_node: device_name is the SDL joystick name, not a path.
            # Empty name -> use device_id 0 (first joystick SDL sees in /dev/input).
            parameters=[{'device_id': 0, 'device_name': '', 'autorepeat_rate': 20.0}],
            output='screen',
        ),
        Node(
            package='joystick_pkg', executable='diff_drive_joystick',
            name='diff_drive_joystick', output='screen',
            parameters=[{
                'deadman_button': deadman_button,
                'scale_linear': scale_linear,
                'scale_angular': scale_angular,
                'joy_topic': '/cmd_vel/joy',
                'enable_topic': '/teleop/enable',
            }],
        ),
    ])
