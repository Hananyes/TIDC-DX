import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():

    arena_share = get_package_share_directory('arena_ide')
    slam_share = get_package_share_directory('slam_toolbox')

    return LaunchDescription([

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    slam_share,
                    'launch',
                    'online_async_launch.py'
                )
            ),
            launch_arguments={
                'use_sim_time': 'true',
                'slam_params_file': os.path.join(
                    arena_share,
                    'config',
                    'slam.yaml'
                )
            }.items()
        )

    ])
