"""Configuration-to-ROS/marker regression checks; no simulator or ROS graph."""
import copy
import importlib.util
import json
import os
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import yaml
from launch import LaunchContext
from launch.actions import IncludeLaunchDescription

PACKAGE = Path(__file__).resolve().parents[1]
ROOT = PACKAGE.parents[1]
spec = importlib.util.spec_from_file_location('project_launch_config', PACKAGE / 'launch/project.launch.py')
project = importlib.util.module_from_spec(spec)
spec.loader.exec_module(project)


class ProjectConfigTests(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory(prefix='project-route-config-')
        self.addCleanup(self.folder.cleanup)
        environment = patch.dict(os.environ, {'ROS_LOG_DIR': str(Path(self.folder.name) / 'ros-logs')})
        environment.start()
        self.addCleanup(environment.stop)
        self.path = Path(self.folder.name) / 'project.yaml'
        self.config = yaml.safe_load((PACKAGE / 'config/project.yaml').read_text())

    def load(self, config=None):
        self.path.write_text(yaml.safe_dump(self.config if config is None else config, sort_keys=False))
        return project.load_project_config(self.path, ROOT)

    def test_user_station_mapping_route_and_paths(self):
        _, params = self.load()
        self.assertEqual(params['station_names'], ['A', 'B', 'C'])
        self.assertEqual(params['station_x'], [1.5, -1.0, 0.5])
        self.assertEqual(params['station_y'], [-0.55, -0.5, 1.0])
        self.assertTrue(all(type(value) is float for value in params['station_x'] + params['station_y']))
        self.assertEqual(params['inspection_route'], ['A', 'C', 'B'])
        self.assertEqual(params['photo_directory'], str(ROOT / 'data/photos'))
        self.assertNotIn('HOME', params['station_names'])

    def test_duplicate_yaml_keys_rejected(self):
        text = (PACKAGE / 'config/project.yaml').read_text()
        variants = [text.replace('  C: {x: 0.5, y: 1.0}', '  A: {x: 0.5, y: 1.0}'),
                    text.replace('A: {x: 1.5, y: -0.55}', 'A: {x: 1.5, x: 2.0, y: -0.55}')]
        for value in variants:
            with self.subTest(value=value):
                self.path.write_text(value)
                with self.assertRaisesRegex(ValueError, 'Duplicate YAML key'):
                    project.load_project_config(self.path, ROOT)

    def test_invalid_station_names_and_empty_mapping_rejected(self):
        for name in ('HOME', '', '1A', 'A B', 'A/B', 7):
            with self.subTest(name=name):
                value = copy.deepcopy(self.config)
                value['stations'] = {name: {'x': 1.0, 'y': 2.0}}
                with self.assertRaisesRegex(ValueError, 'Invalid station name'):
                    self.load(value)
        value = copy.deepcopy(self.config)
        value['stations'] = {}
        with self.assertRaisesRegex(ValueError, 'nonempty mapping'):
            self.load(value)

    def test_non_numeric_non_finite_and_malformed_points_rejected(self):
        for coordinate in (True, '1.5', None, float('nan'), float('inf'), -float('inf')):
            with self.subTest(coordinate=coordinate):
                value = copy.deepcopy(self.config)
                value['stations']['C']['x'] = coordinate
                with self.assertRaisesRegex(ValueError, 'finite number'):
                    self.load(value)
        for point in ([1, 2], {'x': 1}, {'x': 1, 'y': 2, 'z': 3}):
            with self.subTest(point=point):
                value = copy.deepcopy(self.config)
                value['stations']['C'] = point
                with self.assertRaisesRegex(ValueError, 'contain x and y'):
                    self.load(value)

    def test_route_validation_and_repeated_visits(self):
        for route in ([], 'A,C,B', None, ['A', 'UNKNOWN'], ['HOME'], ['A', 1]):
            with self.subTest(route=route):
                value = copy.deepcopy(self.config)
                value['inspection']['route'] = route
                with self.assertRaises(ValueError):
                    self.load(value)
        value = copy.deepcopy(self.config)
        value['inspection']['route'] = ['C', 'A', 'C', 'B']
        _, params = self.load(value)
        self.assertEqual(params['inspection_route'], ['C', 'A', 'C', 'B'])

    def test_old_custom_config_remains_usable(self):
        value = copy.deepcopy(self.config)
        value.pop('stations')
        value.pop('inspection')
        params = value['transport_server']['ros__parameters']
        params.pop('photo_directory')
        params.update(station_a_x=3, station_a_y=4, station_b_x=5, station_b_y=6,
                      photo_a_directory='custom/photos/A', photo_b_directory='custom/photos/B')
        _, parsed = self.load(value)
        self.assertEqual(parsed['station_names'], ['A', 'B'])
        self.assertEqual(parsed['station_x'], [3.0, 5.0])
        self.assertEqual(parsed['inspection_route'], ['A', 'B'])
        self.assertEqual(parsed['photo_directory'], str(ROOT / 'custom/photos'))
        self.assertEqual(parsed['photo_a_directory'], str(ROOT / 'custom/photos/A'))

    def test_scene_receives_the_same_station_coordinates(self):
        self.load()
        context = LaunchContext()
        context.launch_configurations.update(project_root=str(ROOT), config_file=str(self.path))
        original = project.get_package_share_directory
        project.get_package_share_directory = lambda name: str(ROOT / 'src' / name)
        self.addCleanup(setattr, project, 'get_package_share_directory', original)
        actions = project.start_project(context)
        scene = next(action for action in actions if isinstance(action, IncludeLaunchDescription))
        arguments = dict(scene.launch_arguments)
        self.assertEqual(json.loads(arguments['station_names']), ['HOME', 'A', 'B', 'C'])
        self.assertEqual(json.loads(arguments['station_x']), [-2.0, 1.5, -1.0, 0.5])
        self.assertEqual(json.loads(arguments['station_y']), [-0.5, -0.55, -0.5, 1.0])

    def test_marker_labels_and_positions_follow_parameters(self):
        observer_path = ROOT / 'src/behavior_tree_ros/tests'
        sys.path.insert(0, str(observer_path))
        self.addCleanup(sys.path.remove, str(observer_path))
        import bt_scene_observer
        observer = bt_scene_observer.SceneObserver.__new__(bt_scene_observer.SceneObserver)
        values = {'board_x': 0.0, 'board_y': -3.3, 'frame_id': 'map',
                  'station_names': ['HOME', 'A', 'B', 'C'],
                  'station_x': [-2.0, 1.5, -1.0, 0.5], 'station_y': [-0.5, -0.55, -0.5, 1.0]}
        observer.value = values.__getitem__
        observer.state = bt_scene_observer.SceneState()
        from builtin_interfaces.msg import Time
        observer.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time()))
        captured = []
        observer.publisher = SimpleNamespace(publish=captured.append)
        observer.publish_markers()
        labels = {marker.text: marker for marker in captured[0].markers if marker.text in values['station_names']}
        self.assertEqual(set(labels), {'HOME', 'A', 'B', 'C'})
        self.assertEqual(labels['C'].pose.position.x, 0.5)
        self.assertAlmostEqual(labels['C'].pose.position.y, 1.35)
        identifiers = [marker.id for marker in captured[0].markers]
        self.assertEqual(len(identifiers), len(set(identifiers)))


if __name__ == '__main__':
    unittest.main()
