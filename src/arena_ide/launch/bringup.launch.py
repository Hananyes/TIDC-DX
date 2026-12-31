import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction
)
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():

    pkg = get_package_share_directory('arena_ide')
    nav2 = get_package_share_directory('nav2_bringup')

    launch_dir = os.path.join(pkg, 'launch')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'arena.launch.py')
        )
    )

    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'lidar.launch.py')
        )
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'slam.launch.py')
        ),
        condition=LaunchConfigurationEquals('mode', 'mapping')
    )

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2, 'launch', 'localization_launch.py')
        ),
        launch_arguments={
            'map': os.path.join(
                pkg, 'maps', 'arena_map_clean.yaml'
            ),
            'params_file': os.path.join(
                pkg, 'config', 'amcl.yaml'
            ),
            'use_sim_time': 'true',
            'autostart': 'true',
            'use_composition': 'False'
        }.items(),
        condition=LaunchConfigurationEquals(
            'mode', 'localization'
        )
    )

    # Tanpa AMCL: map -> odom tetap sesuai pose spawn di arena.world
    static_localization = [
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            parameters=[{
                'use_sim_time': True,
                'yaml_filename': os.path.join(
                    pkg, 'maps', 'arena_map_clean.yaml')
            }],
            output='screen',
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('mode'), "' in ('static', 'truth')"
            ]))
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            parameters=[{
                'use_sim_time': True,
                'autostart': True,
                'node_names': ['map_server']
            }],
            output='screen',
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('mode'), "' in ('static', 'truth')"
            ]))
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_to_odom',
            arguments=[
                '--x', '-3.0', '--y', '4.0', '--yaw', '0.0',
                '--frame-id', 'map', '--child-frame-id', 'odom'
            ],
            condition=LaunchConfigurationEquals('mode', 'static')
        ),
        Node(
            package='arena_ide',
            executable='truth_localization.py',
            name='truth_localization',
            parameters=[{'use_sim_time': True}],
            output='screen',
            condition=LaunchConfigurationEquals('mode', 'truth')
        )
    ]

    motion_controller = Node(
        package='arena_ide',
        executable='motion_controller.py',
        name='motion_controller',
        output='screen',
        condition=LaunchConfigurationEquals(
            'control', 'motion'
        )
    )

    teleop = Node(
        package='teleop_twist_keyboard',
        executable='teleop_twist_keyboard',
        name='teleop_keyboard',
        prefix='xterm -e',
        output='screen',
        remappings=[
            ('cmd_vel', '/amr/cmd_vel')
        ],
        parameters=[{
            'speed': 0.15,
            'turn': 0.4
        }],
        condition=LaunchConfigurationEquals(
            'control', 'keyboard'
        )
    )


    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[
            os.path.join(pkg, 'config', 'ekf.yaml')
        ],
        output='screen'
    )

    return LaunchDescription([

        DeclareLaunchArgument(
            'mode',
            default_value='mapping',
            choices=['mapping', 'localization', 'static', 'truth']
        ),

        DeclareLaunchArgument(
            'control',
            default_value='keyboard',
            choices=['keyboard', 'motion', 'none']
        ),

        SetEnvironmentVariable('GAZEBO_IP', '127.0.0.1'),
        SetEnvironmentVariable(
            'GAZEBO_MASTER_URI',
            'http://127.0.0.1:11345'
        ),
        SetEnvironmentVariable('IGN_IP', '127.0.0.1'),

        gazebo,
        ekf,

        TimerAction(
            period=3.0,
            actions=[lidar]
        ),

        TimerAction(
            period=5.0,
            actions=[slam, localization] + static_localization
        ),

        TimerAction(
            period=7.0,
            actions=[teleop, motion_controller]
        )

    ])
