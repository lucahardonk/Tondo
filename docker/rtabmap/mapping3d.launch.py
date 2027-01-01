"""RTAB-Map 3D mapping for Tondo: Kinect v1 RGB-D + wheel odometry + RPLidar /scan.

Starts only the rtabmap SLAM node, which publishes map -> odom. It publishes no
velocity commands. The database is written to ~/.ros/rtabmap/rtabmap.db, which
the compose service "rtabmap" mounts from the host (~/Tondo/maps/rtabmap).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument(
            'database_path', default_value='/home/tondo/.ros/rtabmap/rtabmap.db'),
        DeclareLaunchArgument(
            'delete_db_on_start', default_value='true',
            description='Start a fresh map (false = continue the previous database).'),
        DeclareLaunchArgument('frame_id', default_value='base_footprint'),
    ]

    def make_node(context):
        db = LaunchConfiguration('database_path').perform(context)
        delete_db = LaunchConfiguration('delete_db_on_start').perform(context)
        frame_id = LaunchConfiguration('frame_id').perform(context)
        params = {
            'use_sim_time': False,
            'frame_id': frame_id,
            'odom_frame_id': 'odom',
            'map_frame_id': 'map',
            'publish_tf': True,
            'subscribe_depth': True,
            'subscribe_rgb': True,
            'subscribe_scan': True,
            'subscribe_odom': True,
            'approx_sync': True,
            'approx_sync_max_interval': 0.1,
            'topic_queue_size': 30,
            'sync_queue_size': 30,
            'qos_image': 2,
            'qos_camera_info': 2,
            'qos_scan': 2,
            'qos_odom': 1,
            'database_path': db,
            'Grid/Sensor': '2',
            'Grid/RangeMax': '5.0',
            'Grid/CellSize': '0.05',
            'Grid/3D': 'true',
            'Reg/Strategy': '0',
            'RGBD/NeighborLinkRefining': 'true',
            'RGBD/ProximityBySpace': 'true',
            'RGBD/AngularUpdate': '0.05',
            'RGBD/LinearUpdate': '0.05',
            'Rtabmap/DetectionRate': '1.0',
            'Mem/IncrementalMemory': 'true',
        }
        node_args = ['--delete_db_on_start'] if delete_db.lower() in ('true', '1') else []
        return [Node(
            package='rtabmap_slam', executable='rtabmap', name='rtabmap', output='screen',
            parameters=[params],
            remappings=[
                ('rgb/image', '/kinect/rgb/image_raw'),
                ('depth/image', '/kinect/depth/image_raw'),
                ('rgb/camera_info', '/kinect/rgb/camera_info'),
                ('odom', '/odom'),
                ('scan', '/scan'),
            ],
            arguments=node_args,
        )]

    return LaunchDescription(args + [OpaqueFunction(function=make_node)])
