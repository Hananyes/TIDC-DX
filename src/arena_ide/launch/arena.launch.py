import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():

    pkg_share = get_package_share_directory('arena_ide')
    gazebo_share = get_package_share_directory('gazebo_ros')

    world_path = os.path.join(pkg_share, 'worlds', 'arena.world')
    models_path = os.path.join(pkg_share, 'models')

    model_path = os.pathsep.join(filter(None, [
        models_path,
        os.environ.get('GAZEBO_MODEL_PATH', '')
    ]))

    return LaunchDescription([

        SetEnvironmentVariable(
            name='GAZEBO_MODEL_PATH',
            value=model_path
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_share, 'launch', 'gazebo.launch.py')
            ),
            launch_arguments={
                'world': world_path,
                'verbose': 'true'
            }.items()
        )

    ])
