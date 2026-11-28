"""Launch one mission server for transport and inspection tasks."""
from pathlib import Path
import json
import math
import os
import re

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


class UniqueKeyLoader(yaml.SafeLoader):
    pass


def unique_mapping(loader, node, deep=False):
    loader.flatten_mapping(node)
    values = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=deep)
        if not isinstance(key, (str, int, float, bool)):
            raise ValueError('YAML mapping keys must be scalar values')
        if key in values:
            raise ValueError(f'Duplicate YAML key: {key}')
        values[key] = loader.construct_object(value_node, deep=deep)
    return values


UniqueKeyLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, unique_mapping)


def finite_number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f'{name} must be a finite number')
    try:
        result = float(value)
    except OverflowError as error:
        raise ValueError(f'{name} must be a finite number') from error
    if not math.isfinite(result):
        raise ValueError(f'{name} must be a finite number')
    return result


def load_project_config(path, root):
    root = Path(root).expanduser().resolve()
    path = Path(path).expanduser()
    path = path if path.is_absolute() else root / path
    with path.open(encoding='utf-8') as stream:
        config = yaml.load(stream, Loader=UniqueKeyLoader)
    if not isinstance(config, dict):
        raise ValueError('Project configuration must be a mapping')
    settings = config['project']
    if type(settings['domain_id']) is not int or not 0 <= settings['domain_id'] <= 232:
        raise ValueError('project.domain_id must be an integer in 0..232')
    if type(settings['gazebo_port']) is not int or not 1024 <= settings['gazebo_port'] <= 65535:
        raise ValueError('project.gazebo_port must be an integer in 1024..65535')
    if type(settings['use_rviz']) is not bool:
        raise ValueError('project.use_rviz must be a boolean')
    params = dict(config['transport_server']['ros__parameters'])
    # Accept earlier custom files that used fixed A/B coordinates and folders.
    if 'stations' in config:
        stations = config['stations']
    else:
        stations = {'A': {'x': params.get('station_a_x', 1.5), 'y': params.get('station_a_y', -0.55)},
                    'B': {'x': params.get('station_b_x', -1.0), 'y': params.get('station_b_y', -0.5)}}
    if not isinstance(stations, dict) or not stations:
        raise ValueError('stations must be a nonempty mapping')
    names, xs, ys = [], [], []
    for name, point in stations.items():
        if not isinstance(name, str) or not re.fullmatch(r'[A-Za-z][A-Za-z0-9_-]*', name) or name == 'HOME':
            raise ValueError(f'Invalid station name: {name}; HOME is reserved')
        if not isinstance(point, dict) or set(point) != {'x', 'y'}:
            raise ValueError(f'stations.{name} must contain x and y')
        names.append(name)
        xs.append(finite_number(point['x'], f'stations.{name}.x'))
        ys.append(finite_number(point['y'], f'stations.{name}.y'))
    if 'inspection' not in config and 'stations' not in config:
        route = ['A', 'B']
    else:
        inspection = config.get('inspection')
        if not isinstance(inspection, dict):
            raise ValueError('inspection.route is required')
        route = inspection.get('route')
    if not isinstance(route, list) or not route:
        raise ValueError('inspection.route must be a nonempty list')
    if any(not isinstance(name, str) or name not in stations for name in route):
        raise ValueError('inspection.route contains an unknown station')
    params.update(station_names=names, station_x=xs, station_y=ys, inspection_route=list(route))
    for key in ('home_x', 'home_y'):
        params[key] = finite_number(params.get(key, -2.0 if key == 'home_x' else -0.5), key)
    old_runner = config.get('behavior_tree_runner', {}).get('ros__parameters', {})
    for key in ('photo_a_directory', 'photo_b_directory', 'report_directory'):
        if key not in params and key in old_runner:
            params[key] = old_runner[key]
    params.setdefault('photo_directory', str(Path(params.get('photo_a_directory', 'data/photos/A')).parent))
    for key in ('photo_directory', 'photo_a_directory', 'photo_b_directory', 'report_directory', 'history_file'):
        if key in params:
            value = Path(params[key]).expanduser()
            params[key] = str((root / value).resolve() if not value.is_absolute() else value.resolve())
    return settings, params


def start_project(context):
    root = Path(LaunchConfiguration('project_root').perform(context)).expanduser().resolve()
    path = Path(LaunchConfiguration('config_file').perform(context)).expanduser()
    path = path if path.is_absolute() else root / path
    settings, params = load_project_config(path, root)
    own = Path(get_package_share_directory('behavior_tree_ros'))
    scene = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(own / 'launch/warehouse_scene.launch.py')),
        launch_arguments={
            'use_rviz': str(settings['use_rviz']).lower(),
            'gazebo_port': str(settings['gazebo_port']),
            'domain_id': str(settings['domain_id']),
            'use_panel': 'false',
            'runner_logger': 'transport_server',
            'station_names': json.dumps(['HOME'] + params['station_names']),
            'station_x': json.dumps([params['home_x']] + params['station_x']),
            'station_y': json.dumps([params['home_y']] + params['station_y']),
        }.items())
    runner = Node(
        package='warehouse_mission_manager', executable='transport_server',
        name='transport_server', output='screen', parameters=[params],
        remappings=[('/intel_realsense_r200_depth/image_raw',
                     settings.get('camera_topic', '/intel_realsense_r200_depth/image_raw'))])
    print(f'Unified mission server, config={path.resolve()}, ROS_DOMAIN_ID={settings["domain_id"]}')
    return [
        SetEnvironmentVariable('ROS_DOMAIN_ID', str(settings['domain_id'])),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', str(own / 'config/fastdds_scene.xml')),
        scene, runner,
        RegisterEventHandler(OnProcessExit(target_action=runner,
            on_exit=[EmitEvent(event=Shutdown(reason='Project runner exited'))])),
    ]


def generate_launch_description():
    own = Path(get_package_share_directory('warehouse_mission_manager'))
    return LaunchDescription([
        DeclareLaunchArgument('project_root', default_value=os.getcwd()),
        DeclareLaunchArgument('config_file', default_value=str(own / 'config/project.yaml')),
        OpaqueFunction(function=start_project),
    ])
