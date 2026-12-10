"""Start contestant scaffolding, optionally alongside the supplied simulator."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def generate_launch_description():
    simulation = LaunchConfiguration('simulation')
    gui = LaunchConfiguration('gui')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    platform = get_package_share_directory('smart_car_description')
    navigation = get_package_share_directory('round2_navigation')

    # Use patched URDF (passes controller config path via xacro arg)
    xacro_file = os.path.join(navigation, 'urdf', 'smart_car.urdf.xacro')
    # Workspace is on an ASCII-only path, so the package's own config is used
    # directly; no /tmp copy is needed.
    # Use the workspace copy so the steering wheel order can be corrected
    # without touching the upstream package.
    controller_config = os.path.join(navigation, 'config', 'ackermann_controllers_solution.yaml')
    doc = xacro.process_file(xacro_file, mappings={'controller_config_path': controller_config})
    robot_desc = doc.toxml()

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
        condition=IfCondition(simulation)
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')),
        launch_arguments={
            'world': os.path.join(platform, 'worlds', 'map.world'),
            'gui': gui,
            'verbose': 'true'
        }.items(),
        condition=IfCondition(simulation)
    )

    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'smart_car',
                   '-x', '-6.0', '-y', '-13.0', '-z', '0.1'],
        output='screen',
        condition=IfCondition(simulation)
    )

    pedestrian_patrol = Node(
        package='smart_car_description',
        executable='pedestrian_patrol.py',
        parameters=[{'use_sim_time': True}],
        output='screen',
        condition=IfCondition(simulation)
    )

    load_joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen',
        condition=IfCondition(simulation)
    )

    load_ackermann_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['ackermann_steering_controller', '--param-file', controller_config],
        output='screen',
        condition=IfCondition(simulation)
    )

    load_controllers = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_entity,
            on_exit=[load_joint_state_broadcaster, load_ackermann_controller]
        ),
        condition=IfCondition(simulation)
    )

    return LaunchDescription([
        DeclareLaunchArgument('simulation', default_value='false',
                              description='Start the supplied Gazebo Classic platform.'),
        DeclareLaunchArgument('gui', default_value='false',
                              description='Open Gazebo GUI when simulation is enabled.'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use /clock; set false for scaffold-only checks.'),
        gazebo,
        robot_state_publisher,
        spawn_entity,
        load_controllers,
        pedestrian_patrol,
        Node(package='round2_navigation', executable='cmd_vel_adapter',
             name='cmd_vel_adapter', output='screen',
             parameters=[os.path.join(navigation, 'config', 'adapter.yaml'),
                         {'use_sim_time': use_sim_time}]),
        Node(package='round2_perception', executable='sensor_monitor',
             name='sensor_monitor', output='screen', parameters=[{'use_sim_time': use_sim_time}]),
        Node(package='round2_mission', executable='mission_manager',
             name='mission_manager', output='screen', parameters=[{'use_sim_time': use_sim_time}]),
    ])
