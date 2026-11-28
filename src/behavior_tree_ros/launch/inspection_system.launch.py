import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

# def generate_launch_description():
#     package_dir = get_package_share_directory("behavior_tree_ros")

#     # 复用已有场景，关闭旧控制面板。
#     scene = IncludeLaunchDescription(
#         PythonLaunchDescriptionSource(
#             os.path.join(package_dir, "launch", "warehouse_scene.launch.py")
#         ),
#         launch_arguments={
#             "use_panel": "false",
#             "domain_id": "77",
#             "gazebo_port": "11379",
#         }.items(),
#     )

#     # 启动行为树，等待 /start_inspection。
#     runner = Node(
#         package="behavior_tree_ros",
#         executable="ros_tree",
#         output="screen",
#         parameters=[{
#             "navigation_action": "/navigate_to_pose",
#             "use_sim_time": True,
#             "navigation_timeout": 75,
#         }],
#     )

#     return LaunchDescription([
#         SetEnvironmentVariable("ROS_DOMAIN_ID", "77"),
#         SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
#         scene,
#         runner,
#     ])


def generate_launch_description():
    # 
    package_dir = get_package_share_directory("behavior_tree_ros")
    #
    params_file = os.path.join(package_dir, "config", "inspection.yaml")

    # 复用已有场景，关闭旧控制面板
    scene = IncludeLaunchDescription(
    PythonLaunchDescriptionSource(
        os.path.join(package_dir, "launch", "warehouse_scene.launch.py")
    ),
    launch_arguments={
        "use_panel": "false",
        "domain_id": "77",
        "gazebo_port": "11379",
        "use_composition": "False",
    }.items(),
    )

    # 启动行为树，等待 /start_inspection。
    runner = Node(
        package="behavior_tree_ros",
        executable="ros_tree",
        output="screen",
        parameters=[params_file],
    )

    return LaunchDescription([
        SetEnvironmentVariable("ROS_DOMAIN_ID", "77"),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
        scene,
        runner,
    ])