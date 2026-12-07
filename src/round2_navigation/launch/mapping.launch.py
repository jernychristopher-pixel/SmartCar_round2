"""Map from the running vehicle's laser scan and odometry TF."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = Path(get_package_share_directory('round2_navigation')) / 'config'
    clock = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node',
             name='slam_toolbox', parameters=[str(config / 'mapping.yaml'), clock],
             output='screen'),
        Node(package='rviz2', executable='rviz2', name='mapping_view',
             arguments=['-d', str(config / 'mapping.rviz')], parameters=[clock],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
