import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    pkg = get_package_share_directory('arena_ide')

    sdf_path = os.path.join(
        pkg, 'models', 'amr', 'model.sdf'
    )

    root = ET.parse(sdf_path).getroot()

    sensor = root.find(
        ".//link[@name='base_link']/sensor[@name='rplidar']"
    )

    if sensor is None:
        raise RuntimeError('RPLIDAR tidak ditemukan')

    x, y, z, roll, pitch, yaw = map(
        float,
        sensor.findtext('pose', '0 0 0 0 0 0').split()
    )

    config = os.path.join(pkg, 'config', 'lidar_filter.yaml')
    rviz = os.path.join(pkg, 'rviz', 'amr.rviz')

    return LaunchDescription([

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='lidar_tf',
            arguments=[
                '--x', str(x),
                '--y', str(y),
                '--z', str(z),
                '--roll', str(roll),
                '--pitch', str(pitch),
                '--yaw', str(yaw),
                '--frame-id', 'base_link',
                '--child-frame-id', 'laser_link'
            ]
        ),

        Node(
            package='laser_filters',
            executable='scan_to_scan_filter_chain',
            name='lidar_self_filter',
            parameters=[config],
            remappings=[
                ('scan', '/scan'),
                ('scan_filtered', '/scan_filtered')
            ],
            output='screen'
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz] if os.path.isfile(rviz) else [],
            parameters=[{'use_sim_time': True}],
            output='screen'
        )

    ])
