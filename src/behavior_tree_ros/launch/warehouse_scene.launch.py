"""One-command visual classroom: Nav2 simulation, BT log markers and buttons."""
import os
from typing import List
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, RegisterEventHandler, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    own = get_package_share_directory('behavior_tree_ros')
    panel = Node(package='behavior_tree_ros', executable='scene_control', output='screen',
                 condition=IfCondition(LaunchConfiguration('use_panel')))
    return LaunchDescription([
        DeclareLaunchArgument('domain_id', default_value='73'),
        DeclareLaunchArgument('gazebo_port', default_value='11375'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('use_panel', default_value='true'),
        DeclareLaunchArgument('runner_logger', default_value='behavior_tree_runner'),
        DeclareLaunchArgument('station_names', default_value='["START", "WAREHOUSE"]'),
        DeclareLaunchArgument('station_x', default_value='[-2.0, 1.5]'),
        DeclareLaunchArgument('station_y', default_value='[-0.5, -0.55]'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('domain_id')),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', os.path.join(own, 'config', 'fastdds_scene.xml')),
        SetEnvironmentVariable('QT_AUTO_SCREEN_SCALE_FACTOR', '0'),
        SetEnvironmentVariable('QT_FONT_DPI', '96'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(own, 'launch', 'nav2_lesson.launch.py')),
            launch_arguments={'use_rviz': LaunchConfiguration('use_rviz'),
                              'gazebo_port': LaunchConfiguration('gazebo_port'),
                              'rviz_config_file': os.path.join(own, 'config', 'nav2_scene.rviz'),
                              'station_delay_ms': '800'}.items()),
        Node(package='behavior_tree_ros', executable='bt_scene_observer', output='screen',
             parameters=[{'use_sim_time': True, 'board_y': -3.3,
                          'runner_logger': LaunchConfiguration('runner_logger'),
                          'station_names': ParameterValue(LaunchConfiguration('station_names'), value_type=List[str]),
                          'station_x': ParameterValue(LaunchConfiguration('station_x'), value_type=List[float]),
                          'station_y': ParameterValue(LaunchConfiguration('station_y'), value_type=List[float])}]),
        panel,
        RegisterEventHandler(OnProcessExit(target_action=panel,
            on_exit=[EmitEvent(event=Shutdown(reason='Teaching control panel closed'))])),
    ])
