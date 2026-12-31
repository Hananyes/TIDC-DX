import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    ExecuteProcess,
    RegisterEventHandler,
    SetEnvironmentVariable,
    GroupAction,
    LogInfo
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.conditions import IfCondition

from launch_ros.actions import Node


def generate_launch_description():

    pkg = get_package_share_directory('arena_ide')
    nav2_pkg = get_package_share_directory('nav2_bringup')

    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')

    # Gazebo, robot, LiDAR, AMCL, RViz
    simulation = GroupAction([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg, 'launch', 'bringup.launch.py')
            ),
            launch_arguments={
                'mode': PythonExpression([
                    "{'amcl': 'localization'}.get('",
                    LaunchConfiguration('localization'), "', '",
                    LaunchConfiguration('localization'), "')"
                ]),
                'control': 'none'
            }.items()
        )
    ], scoped=False)

    # Navigation2
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_pkg, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'autostart': 'true',
            'use_composition': 'False',
            'params_file': os.path.join(pkg, 'config', 'nav2.yaml')
        }.items()
    )

    # Sambungkan output Nav2 ke motor
    relay = Node(
        package='topic_tools',
        executable='relay',
        name='nav2_cmd_vel_relay',
        arguments=['/cmd_vel', cmd_vel_topic],
        output='screen',
        condition=IfCondition(
            PythonExpression([
                "'", cmd_vel_topic, "' != '/cmd_vel'"
            ])
        )
    )

    # Tunggu hingga AMCL menghasilkan TF
    wait_script = """
import time
import rclpy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

rclpy.init()

node = rclpy.create_node('wait_for_localization')
buffer = Buffer()
listener = TransformListener(buffer, node)

print('Waiting for AMCL localization...', flush=True)

deadline = time.monotonic() + 120

while rclpy.ok() and time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.2)

    if buffer.can_transform('map', 'base_link', Time()):
        print('Localization ready. Starting Nav2.', flush=True)
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit(0)

print('ERROR: TF map -> base_link unavailable.', flush=True)

node.destroy_node()

if rclpy.ok():
    rclpy.shutdown()

raise SystemExit(1)
"""

    wait_for_tf = ExecuteProcess(
        cmd=['python3', '-u', '-c', wait_script],
        output='screen'
    )

    def start_navigation(event, context):
        if event.returncode == 0:
            return [
                LogInfo(msg='AMCL ready. Starting Nav2.'),
                navigation,
                relay
            ]

        return [
            LogInfo(msg='Localization failed. Nav2 not started.')
        ]

    return LaunchDescription([
        # Pakai CycloneDDS untuk semua node di launch ini
        SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp'),

        DeclareLaunchArgument(
            'localization',
            default_value='amcl',
            choices=['amcl', 'static', 'truth']
        ),

        DeclareLaunchArgument(
            'cmd_vel_topic',
            default_value='/amr/cmd_vel'
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=wait_for_tf,
                on_exit=start_navigation
            )
        ),

        simulation,
        wait_for_tf
    ])
