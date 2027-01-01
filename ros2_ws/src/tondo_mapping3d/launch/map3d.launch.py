"""Launch del nodo map3d con i parametri di default."""

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    config = PathJoinSubstitution(
        [FindPackageShare('tondo_mapping3d'), 'config', 'map3d.yaml']
    )
    return LaunchDescription([
        Node(
            package='tondo_mapping3d',
            executable='map3d',
            name='map3d',
            output='screen',
            parameters=[config],
        ),
    ])
