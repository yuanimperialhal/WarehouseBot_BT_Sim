"""Lesson 23 environment: real Nav2 + Gazebo robot + simulated station/battery."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    own = get_package_share_directory('behavior_tree_ros')
    nav2 = get_package_share_directory('nav2_bringup')
    models = os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'models')
    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('gazebo_port', default_value='11365'),
        DeclareLaunchArgument('station_delay_ms', default_value='0'),
        DeclareLaunchArgument('rviz_config_file', default_value=os.path.join(nav2, 'rviz', 'nav2_default_view.rviz')),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', os.pathsep.join([
            models, '/usr/share/gazebo-11/models', os.environ.get('GAZEBO_MODEL_PATH', '')])),
        SetEnvironmentVariable('GAZEBO_MASTER_URI', ['http://127.0.0.1:', LaunchConfiguration('gazebo_port')]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'tb3_simulation_launch.py')),
            launch_arguments={
                'use_rviz': LaunchConfiguration('use_rviz'),
                'rviz_config_file': LaunchConfiguration('rviz_config_file'),
                'headless': 'True',
                'use_composition': 'False',
                'use_sim_time': 'true',
                'params_file': os.path.join(own, 'config', 'nav2_lesson.yaml'),
                'x_pose': '-2.0', 'y_pose': '-0.5',
            }.items(),
        ),
        Node(package='behavior_tree_ros', executable='mock_station', output='screen',
             parameters=[{'delay_ms': ParameterValue(LaunchConfiguration('station_delay_ms'), value_type=int)}]),
    ])
