"""Nav2 A* + Regulated Pure Pursuit stack for the round-two car.

No nav2_bringup needed: this launch starts map_server, planner_server,
controller_server and a lifecycle manager directly.

Localization is a static map->odom transform for the first bench runs; replace
it with AMCL once the localizer is verified.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('round2_navigation')
    params = os.path.join(share, 'config', 'nav2_astar_rpp.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml = LaunchConfiguration('map_yaml')
    use_static_loc = LaunchConfiguration('use_static_localization')
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')

    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom',
        # Odom frame starts at the spawn pose; map frame is the site frame.
        arguments=[spawn_x, spawn_y, '0', '0', '0', '0', 'map', 'odom'],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_static_loc),
    )

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[params, {'yaml_filename': map_yaml, 'use_sim_time': use_sim_time}],
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[params],
    )

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[params],
        remappings=[('cmd_vel', '/round2/cmd_vel')],
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'autostart': True,
                     'node_names': ['map_server', 'planner_server', 'controller_server']}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('spawn_x', default_value='-6.0'),
        DeclareLaunchArgument('spawn_y', default_value='-13.0'),
        DeclareLaunchArgument('use_static_localization', default_value='true'),
        DeclareLaunchArgument(
            'map_yaml',
            default_value='/home/jerry/SmartCar/22round2-solution/maps/runs/dense-preview/campus.yaml'),
        static_tf,
        map_server,
        planner_server,
        controller_server,
        lifecycle_manager,
    ])
