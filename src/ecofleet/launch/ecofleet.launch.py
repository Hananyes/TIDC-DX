from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # Harus sama dengan navigation.launch.py
        SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp'),
        DeclareLaunchArgument(
            'strategy', default_value='ecofleet',
            choices=['ecofleet', 'baseline']),
        DeclareLaunchArgument('web_host', default_value='127.0.0.1'),
        Node(
            package='ecofleet',
            executable='fleet_manager.py',
            name='fleet_manager',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'strategy': LaunchConfiguration('strategy'),
            }],
        ),
        Node(
            package='ecofleet',
            executable='web_dashboard.py',
            name='web_dashboard',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'host': LaunchConfiguration('web_host'),
            }],
        ),
    ])
