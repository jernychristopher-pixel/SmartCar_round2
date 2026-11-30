"""Start contestant scaffolding, optionally alongside the supplied simulator."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    simulation = LaunchConfiguration('simulation')
    gui = LaunchConfiguration('gui')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    platform = get_package_share_directory('smart_car_description')
    navigation = get_package_share_directory('round2_navigation')
    return LaunchDescription([
        DeclareLaunchArgument('simulation', default_value='false',
                              description='Start the supplied Gazebo Classic platform.'),
        DeclareLaunchArgument('gui', default_value='false',
                              description='Open Gazebo GUI when simulation is enabled.'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use /clock; set false for scaffold-only checks.'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(platform, 'launch', 'spawn_car.launch.py')),
            condition=IfCondition(simulation), launch_arguments={'gui': gui}.items()),
        Node(package='round2_navigation', executable='cmd_vel_adapter',
             name='cmd_vel_adapter', output='screen',
             parameters=[os.path.join(navigation, 'config', 'adapter.yaml'),
                         {'use_sim_time': use_sim_time}]),
        Node(package='round2_perception', executable='sensor_monitor',
             name='sensor_monitor', output='screen', parameters=[{'use_sim_time': use_sim_time}]),
        Node(package='round2_mission', executable='mission_manager',
             name='mission_manager', output='screen', parameters=[{'use_sim_time': use_sim_time}]),
    ])
