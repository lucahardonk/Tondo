import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
def generate_launch_description():
    package_share = get_package_share_directory('tondo_description')
    model_path = os.path.join(package_share, 'urdf', 'tondo_urdf.urdf.xacro')
    rviz_config = os.path.join(package_share, 'rviz', 'rviz_config.rviz')
    enable_rviz = LaunchConfiguration('enable_rviz')

    return LaunchDescription([
        DeclareLaunchArgument('enable_rviz', default_value='false'),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='robot_state_publisher', output='screen',
            parameters=[{'robot_description': _robot_description(model_path)}],
        ),
        Node(
            package='rviz2', executable='rviz2', name='rviz2',
            arguments=['-d', rviz_config], condition=IfCondition(enable_rviz),
            output='screen',
        ),
    ])


def _robot_description(model_path):
    # robot_state_publisher accepts the xacro file through its launch
    # integration in some distributions, but the XML form is portable.
    import xacro
    return xacro.process_file(model_path).toxml()
