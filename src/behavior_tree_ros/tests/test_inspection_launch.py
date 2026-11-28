"""Lesson 31: installed launch wiring and real runner parameter loading.

Graph expansion suppresses all processes. Runtime cases launch only an idle
runner in a separate ROS domain, never simulation or navigation goals.
"""
import contextlib
import os
from pathlib import Path
from ament_index_python.packages import get_package_prefix, get_package_share_directory
import resource
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

os.environ.setdefault('ROS_LOG_DIR', '/tmp/bt_lesson31_yaml_tests/launch_logs')
import yaml
import rclpy
from rcl_interfaces.srv import GetParameters
from std_srvs.srv import Trigger
from launch import LaunchDescription, LaunchService
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import LoadComposableNodes, Node

# Works from the project test directory and from the tutor's temporary draft.
_here = Path(__file__).resolve()
SOURCE = _here.parents[1]
SHARE = Path(get_package_share_directory('behavior_tree_ros'))
BINARY = Path(get_package_prefix('behavior_tree_ros')) / 'lib/behavior_tree_ros/ros_tree'
sys.path.insert(0, str(_here.parent))
from test_ros_service import CapturedProcess


def disable_core_dump():
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))


class InspectionConfigurationTests(unittest.TestCase):
    def test_installed_launch_passes_yaml_and_has_one_independent_runner(self):
        records, component_loads = [], []
        def inspect_node(action, context):
            def resolve(value):
                return perform_substitutions(context, normalize_to_list_of_substitutions(value))
            action._perform_substitutions(context)
            records.append((resolve(action.node_executable),
                            list(action._Node__expanded_parameter_arguments or []),
                            context.environment.get('ROS_DOMAIN_ID')))
            return []
        entry = IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(SHARE / 'launch/inspection_system.launch.py')))
        service = LaunchService(noninteractive=True)
        service.include_launch_description(LaunchDescription([entry]))
        with patch.object(Node, 'execute', autospec=True, side_effect=inspect_node), \
             patch.object(ExecuteProcess, 'execute', return_value=[]), \
             patch.object(LoadComposableNodes, 'execute', side_effect=lambda context: component_loads.append(context)):
            self.assertEqual(service.run(), 0)
        runner = [r for r in records if r[0] == 'ros_tree']
        self.assertEqual(len(runner), 1)
        self.assertEqual(runner[0][1], [(str(SHARE / 'config/inspection.yaml'), True)])
        self.assertFalse(component_loads)
        self.assertFalse(any('component_container' in r[0] or r[0] == 'scene_control' for r in records))
        self.assertTrue(all(r[2] == '77' for r in records))
        self.assertEqual((SHARE / 'config/inspection.yaml').read_bytes(),
                         (SOURCE / 'config/inspection.yaml').read_bytes())
        self.assertEqual((SHARE / 'launch/inspection_system.launch.py').read_bytes(),
                         (SOURCE / 'launch/inspection_system.launch.py').read_bytes())

    @contextlib.contextmanager
    def idle_runner(self, config, domain):
        with tempfile.TemporaryDirectory(prefix='bt-inspection-parameters-') as logs, \
             patch.dict(os.environ, {'ROS_DOMAIN_ID': str(domain), 'ROS_LOCALHOST_ONLY': '1',
                                     'ROS_LOG_DIR': logs, 'RCUTILS_COLORIZED_OUTPUT': '0'}):
            context = rclpy.Context()
            rclpy.init(args=[], context=context)
            node = rclpy.create_node('inspection_parameters_probe', context=context)
            executor = rclpy.executors.SingleThreadedExecutor(context=context)
            executor.add_node(node)
            process = None
            try:
                process = CapturedProcess([str(BINARY), '--ros-args', '--params-file', str(config)])
                def query(service_type, service_name, request):
                    client = node.create_client(service_type, service_name)
                    deadline = time.monotonic() + 8
                    try:
                        while not client.wait_for_service(timeout_sec=0.1):
                            self.assertIsNone(process.process.poll(), process.output())
                            self.assertLess(time.monotonic(), deadline, process.output())
                        future = client.call_async(request)
                        while not future.done():
                            self.assertIsNone(process.process.poll(), process.output())
                            self.assertLess(time.monotonic(), deadline, process.output())
                            executor.spin_once(timeout_sec=0.05)
                        return future.result()
                    finally:
                        node.destroy_client(client)
                yield process, query
                process.interrupt()
                self.assertIn('Shutdown: no pending navigation task', process.output())
                self.assertNotIn('Move: goal sent', process.output())
            finally:
                if process is not None:
                    process.close()
                executor.remove_node(node)
                executor.shutdown(timeout_sec=1)
                node.destroy_node()
                rclpy.shutdown(context=context)

    def read_parameters(self, query):
        response = query(GetParameters, '/behavior_tree_runner/get_parameters',
                         GetParameters.Request(names=['navigation_action', 'use_sim_time', 'navigation_timeout']))
        return (response.values[0].string_value, response.values[1].bool_value,
                response.values[2].integer_value)

    def test_real_runner_loads_yaml_and_stays_idle(self):
        with self.idle_runner(SHARE / 'config/inspection.yaml', 231) as (process, query):
            self.assertEqual(self.read_parameters(query), ('/navigate_to_pose', True, 75))
            status = query(Trigger, '/inspection_status', Trigger.Request())
            self.assertTrue(status.success)
            self.assertEqual(status.message, 'IDLE')
            self.assertNotIn('Move: goal sent', process.output())

    def test_wrong_node_name_leaves_cpp_defaults(self):
        # ROS only applies a named parameter section to the matching node.
        with tempfile.TemporaryDirectory(prefix='bt-wrong-parameter-node-') as folder:
            config = Path(folder) / 'wrong_node.yaml'
            config.write_text(yaml.safe_dump({'wrong_runner_name': {'ros__parameters': {
                'navigation_action': '/navigate_to_pose', 'use_sim_time': True, 'navigation_timeout': 75}}}))
            with self.idle_runner(config, 232) as (process, query):
                self.assertEqual(self.read_parameters(query), ('/mock_navigate_to_pose', False, 20))

    def check_rejected_file(self, config, expected):
        with tempfile.TemporaryDirectory(prefix='bt-invalid-parameters-') as logs:
            env = dict(os.environ, ROS_DOMAIN_ID='230', ROS_LOCALHOST_ONLY='1', ROS_LOG_DIR=logs,
                       RCUTILS_COLORIZED_OUTPUT='0')
            result = subprocess.run([str(BINARY), '--ros-args', '--params-file', str(config)],
                                    capture_output=True, text=True, timeout=8, env=env,
                                    cwd=logs, preexec_fn=disable_core_dump)
            output = result.stdout + result.stderr
            self.assertNotEqual(result.returncode, 0, output)
            self.assertIn(expected, output)
            self.assertNotIn('Move: goal sent', output)

    def test_runner_rejects_wrong_timeout_type(self):
        with tempfile.TemporaryDirectory(prefix='bt-wrong-parameter-type-') as folder:
            config = Path(folder) / 'wrong_type.yaml'
            config.write_text(yaml.safe_dump({'behavior_tree_runner': {'ros__parameters': {
                'navigation_timeout': 'not-an-integer'}}}))
            self.check_rejected_file(config, 'navigation_timeout')

    def test_runner_rejects_explicit_missing_yaml(self):
        with tempfile.TemporaryDirectory(prefix='bt-missing-parameters-') as folder:
            self.check_rejected_file(Path(folder) / 'missing.yaml', 'params')


if __name__ == '__main__':
    unittest.main(verbosity=2)
