"""Verify shared scheduling while preserving the original two business flows.

The fixture owns a controlled Nav2 Action server, /check_station and a small
sensor_msgs/Image publisher. It never starts Gazebo or publishes motor commands.
Run only with ROS_DOMAIN_ID=116 and the unified workspace sourced.
"""

import os
from pathlib import Path
import shlex
import signal
import subprocess
import time

import cv2
import pytest
import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger
from warehouse_mission_manager.action import Transport
from warehouse_mission_manager.srv import SetTransportPaused

from test_lesson36_charge import Station


class UnifiedStation(Station):
    def __init__(self, directory):
        super().__init__(directory / 'unified-server.log', external_station=False)
        self.directory = directory
        self.reading = 80.0
        self.images_enabled = True
        self.overlapping_navigation = False
        self.arrival_times = {}
        self.feedback = {}
        self.station_service = self.node.create_service(Trigger, '/check_station', self.check_station)
        self.camera = self.node.create_publisher(
            Image, '/intel_realsense_r200_depth/image_raw', qos_profile_sensor_data)
        self.camera_timer = self.node.create_timer(0.04, self.publish_image)
        self.server_process = None

    def check_station(self, _request, response):
        response.success = True
        response.message = 'test fixture: station ready'
        return response

    def publish_image(self):
        if not self.images_enabled:
            return
        image = Image()
        image.header.stamp = self.node.get_clock().now().to_msg()
        image.header.frame_id = 'test_camera_optical_frame'
        image.width = 48
        image.height = 32
        image.encoding = 'bgr8'
        image.is_bigendian = False
        image.step = image.width * 3
        # A constructed test frame, not an application camera implementation.
        image.data = bytes([25, 85, 175]) * image.width * image.height
        self.camera.publish(image)

    async def drive(self, handle):
        if any(not done.done() for _name, _handle, done in self.goals):
            self.overlapping_navigation = True
        return await super().drive(handle)

    def submit(self, task_id, task_type='transport', pickup=None, dropoff=None):
        if pickup is None:
            pickup = '' if task_type == 'inspection' else 'A'
        if dropoff is None:
            dropoff = '' if task_type == 'inspection' else 'B'
        self.feedback.setdefault(task_id, [])

        def observe(message):
            item = message.feedback
            self.feedback[task_id].append((item.state, item.step))
            self.steps.append(item.step)

        request = Transport.Goal(task_id=task_id, task_type=task_type,
                                 pickup_station=pickup, dropoff_station=dropoff)
        future = self.client.send_goal_async(request, feedback_callback=observe)
        self.until(future.done)
        handle = future.result()
        return handle, handle.get_result_async() if handle.accepted else None

    def complete_navigation(self, number, station, outcome='succeed'):
        self.goal(number, station)
        self.arrival_times[station] = time.time_ns()
        self.finish(number, station, outcome)

    def wrapped_result(self, future):
        self.until(future.done)
        return future.result()

    def release_pending_navigation(self):
        for _name, handle, done in self.goals:
            if done.done():
                continue
            if handle.is_cancel_requested:
                handle.canceled()
            elif handle.is_active:
                handle.abort()
            done.set_result(None)

    def stop_server(self):
        if self.server_process is None:
            return
        process = self.server_process
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        deadline = time.monotonic() + 4
        while process.poll() is None and time.monotonic() < deadline:
            self.release_pending_navigation()
            rclpy.spin_once(self.node, timeout_sec=0.05)
        if process.poll() is None:
            process.kill()
        process.wait(timeout=3)
        self.release_pending_navigation()
        self.spin_for(0.1)


@pytest.fixture
def unified_station(tmp_path, request, monkeypatch):
    if os.environ.get('ROS_DOMAIN_ID') != '116':
        pytest.skip('Unified task tests require the isolated ROS_DOMAIN_ID=116')
    rclpy.init()
    rig = UnifiedStation(tmp_path)
    executable = (Path(get_package_prefix('warehouse_mission_manager')) /
                  'lib/warehouse_mission_manager/transport_server')
    arguments = [str(executable), '--ros-args',
                 '-p', f'navigation_action:={rig.nav_name}',
                 '-p', f'history_file:={tmp_path / "tasks.txt"}',
                 '-p', f'photo_a_directory:={tmp_path / "photos" / "A"}',
                 '-p', f'photo_b_directory:={tmp_path / "photos" / "B"}',
                 '-p', f'report_directory:={tmp_path / "reports"}']
    if hasattr(request, 'param'):
        from test_lesson36_charge import NAMES
        monkeypatch.setitem(NAMES, (0.5, 1.0), 'C')
        arguments += ['-p', "station_names:=['A', 'C']", '-p', 'station_x:=[1.5,0.5]',
                      '-p', 'station_y:=[-0.55,1.0]', '-p', f'inspection_route:={request.param}',
                      '-p', f'photo_directory:={tmp_path / "photos"}']
    environment = dict(os.environ, ROS_LOCALHOST_ONLY='1', ROS_LOG_DIR=str(tmp_path / 'ros'))
    with rig.log_path.open('w') as stream:
        def start_server():
            rig.server_process = subprocess.Popen(arguments, cwd=tmp_path, env=environment,
                                                  stdout=stream, stderr=subprocess.STDOUT)
            assert rig.client.wait_for_server(timeout_sec=10), rig.log_path.read_text()
            rig.until(lambda: rig.battery.get_subscription_count() > 0)

        rig.start_server = start_server
        try:
            start_server()
            yield rig
        finally:
            rig.stop_server()
            rig.node.destroy_timer(rig.camera_timer)
            rig.node.destroy_service(rig.station_service)
            rig.nav.destroy()
            rig.client.destroy()
            rig.node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


def inspection_evidence(message):
    fields = dict(token.split('=', 1) for token in shlex.split(message) if '=' in token)
    assert all(key in fields for key in ('report', 'photo_A', 'photo_B')), message
    return fields


def finish_inspection(station, result, first_goal=1):
    station.complete_navigation(first_goal, 'A')
    station.complete_navigation(first_goal + 1, 'B')
    station.complete_navigation(first_goal + 2, 'HOME')
    wrapped = station.wrapped_result(result)
    assert wrapped.status == GoalStatus.STATUS_SUCCEEDED
    assert wrapped.result.state == 'SUCCEEDED'
    return wrapped.result


def test_transport_and_inspection_use_one_fifo_without_navigation_overlap(unified_station):
    s = unified_station
    first, first_result = s.submit('FIRST', task_type='')  # Empty retains legacy transport behavior.
    s.goal(1, 'A')
    second, second_result = s.submit('SECOND', task_type='inspection')
    third, third_result = s.submit('THIRD')
    assert first.accepted and second.accepted and third.accepted
    s.until(lambda: any(state == 'QUEUED' for state, _step in s.feedback['SECOND']))
    s.until(lambda: any(state == 'QUEUED' for state, _step in s.feedback['THIRD']))
    assert len(s.goals) == 1 and not second_result.done() and not third_result.done()

    for index, name in enumerate(('A', 'B', 'HOME'), 1):
        s.complete_navigation(index, name)
    first_reply = s.wrapped_result(first_result)
    assert first_reply.result.message == 'RETURN_HOME delivered=true'
    finish_inspection(s, second_result, first_goal=4)
    for index, name in enumerate(('A', 'B', 'HOME'), 7):
        s.complete_navigation(index, name)
    assert s.wrapped_result(third_result).result.state == 'SUCCEEDED'
    assert [name for name, _handle, _done in s.goals] == ['A', 'B', 'HOME'] * 3
    assert not s.overlapping_navigation


def test_inspection_saves_real_jpegs_and_duplicate_does_not_repeat_work(unified_station):
    s = unified_station
    first, first_result = s.submit('EVIDENCE', 'inspection')
    assert first.accepted
    s.goal(1, 'A')
    duplicate, duplicate_result = s.submit('EVIDENCE', 'inspection')
    assert duplicate.accepted
    result = finish_inspection(s, first_result)
    assert s.wrapped_result(duplicate_result).result.message == result.message
    evidence = inspection_evidence(result.message)
    for name, key in [('A', 'photo_A'), ('B', 'photo_B')]:
        path = Path(evidence[key])
        assert path.is_file() and path.parent == s.directory / 'photos' / name
        image = cv2.imread(str(path), cv2.IMREAD_COLOR)
        assert image is not None and image.shape == (32, 48, 3)
        assert path.stat().st_mtime_ns >= s.arrival_times[name]
    report = Path(evidence['report'])
    assert report.is_file() and report.parent == s.directory / 'reports'
    text = report.read_text()
    assert 'Tree status: SUCCESS' in text
    assert evidence['photo_A'] in text and evidence['photo_B'] in text

    replay, replay_result = s.submit('EVIDENCE', 'inspection')
    assert replay.accepted
    assert s.wrapped_result(replay_result).result.message == result.message
    s.spin_for(0.2)
    assert len(s.goals) == 3
    assert len(list((s.directory / 'photos').rglob('*.jpg'))) == 2
    assert len(list((s.directory / 'reports').glob('mission_*.txt'))) == 1
    assert s.log_path.read_text().count('Photo: saved ') == 2


def test_task_ids_conflict_across_types_and_invalid_inspection_inputs_are_rejected(unified_station):
    s = unified_station
    first, result = s.submit('SAME', task_type='')
    assert first.accepted
    s.goal(1, 'A')
    duplicate, duplicate_result = s.submit('SAME', task_type='transport')
    assert duplicate.accepted
    conflict, _ = s.submit('SAME', task_type='inspection')
    assert not conflict.accepted
    invalid_station, _ = s.submit('BAD_STATION', 'inspection', pickup='A', dropoff='')
    assert not invalid_station.accepted
    unknown_type, _ = s.submit('BAD_TYPE', task_type='unknown', pickup='', dropoff='')
    assert not unknown_type.accepted
    for index, name in enumerate(('A', 'B', 'HOME'), 1):
        s.complete_navigation(index, name)
    assert s.wrapped_result(result).result.state == 'SUCCEEDED'
    assert s.wrapped_result(duplicate_result).result.message == 'RETURN_HOME delivered=true'
    text = s.log_path.read_text()
    assert text.count('[SAME] SIM LOAD at A') == 1
    assert text.count('[SAME] SIM UNLOAD at B') == 1
    assert 'Photo: saved ' not in text and len(s.goals) == 3


def test_cancel_inspection_waits_for_old_nav_before_dispatching_transport(unified_station):
    s = unified_station
    inspection, inspection_result = s.submit('CANCEL_INSPECTION', 'inspection')
    old_nav, _ = s.goal(1, 'A')
    queued, queued_result = s.submit('AFTER_CANCEL')
    assert inspection.accepted and queued.accepted
    cancellation = inspection.cancel_goal_async()
    s.until(cancellation.done)
    assert cancellation.result().goals_canceling
    s.until(lambda: old_nav.is_cancel_requested)
    s.spin_for(0.7)
    assert len(s.goals) == 1 and not inspection_result.done() and not queued_result.done()
    s.complete_navigation(1, 'A', 'canceled')
    assert s.wrapped_result(inspection_result).result.state == 'CANCELED'
    for index, name in enumerate(('A', 'B', 'HOME'), 2):
        s.complete_navigation(index, name)
    assert s.wrapped_result(queued_result).result.state == 'SUCCEEDED'
    assert not s.overlapping_navigation


def test_missing_camera_returns_home_then_reports_inspection_failure(unified_station):
    s = unified_station
    s.images_enabled = False
    handle, result = s.submit('NO_CAMERA', 'inspection')
    assert handle.accepted
    s.complete_navigation(1, 'A')
    s.goal(2, 'HOME')
    assert not result.done(), 'Inspection completed before its failure return-home navigation ended'
    assert [name for name, _handle, _done in s.goals] == ['A', 'HOME']
    s.complete_navigation(2, 'HOME')
    reply = s.wrapped_result(result)
    assert reply.status == GoalStatus.STATUS_ABORTED and reply.result.state == 'FAILED'
    evidence = inspection_evidence(reply.result.message)
    assert evidence['photo_A'] == '' and evidence['photo_B'] == ''
    report = Path(evidence['report'])
    assert report.is_file()
    assert 'Tree status: FAILURE' in report.read_text()
    assert 'A photo: NO_PHOTO' in report.read_text()
    assert 'B photo: NO_PHOTO' in report.read_text()
    assert 'Photo: camera timeout' in s.log_path.read_text()


def test_pause_inspection_is_explicitly_unsupported_and_does_not_cancel_navigation(unified_station):
    s = unified_station
    handle, result = s.submit('NO_INSPECTION_PAUSE', 'inspection')
    assert handle.accepted
    old_nav, _ = s.goal(1, 'A')
    client = s.node.create_client(SetTransportPaused, '/set_transport_paused')
    try:
        assert client.wait_for_service(timeout_sec=5)
        future = client.call_async(SetTransportPaused.Request(task_id='NO_INSPECTION_PAUSE', paused=True))
        s.until(future.done)
        response = future.result()
        assert not response.success and response.message == 'UNSUPPORTED_TASK_TYPE'
    finally:
        s.node.destroy_client(client)
    s.spin_for(0.2)
    assert not old_nav.is_cancel_requested and len(s.goals) == 1
    finish_inspection(s, result)
    assert 'cancel accepted' not in s.trace


def test_completed_inspection_replays_original_evidence_after_restart(unified_station):
    s = unified_station
    handle, result = s.submit('PERSISTED_INSPECTION', 'inspection')
    assert handle.accepted
    original = finish_inspection(s, result)
    evidence = inspection_evidence(original.message)
    s.stop_server()
    s.start_server()
    duplicate, repeated = s.submit('PERSISTED_INSPECTION', 'inspection')
    assert duplicate.accepted
    replay = s.wrapped_result(repeated)
    assert replay.result.state == 'SUCCEEDED' and replay.result.message == original.message
    assert all(Path(evidence[key]).is_file() for key in ('report', 'photo_A', 'photo_B'))
    assert len(s.goals) == 3
    assert len(list((s.directory / 'photos').rglob('*.jpg'))) == 2
    assert len(list((s.directory / 'reports').glob('mission_*.txt'))) == 1


@pytest.mark.parametrize('unified_station,route', [
    ("['C']", ['C']),
    ("['C','A','C']", ['C', 'A', 'C']),
], indirect=['unified_station'])
def test_changed_catalog_drives_both_trees(unified_station, route):
    s = unified_station
    rejected, _ = s.submit('REMOVED', pickup='B', dropoff='A')
    assert not rejected.accepted
    delivery, delivered = s.submit('DELIVERY', pickup='C', dropoff='A')
    inspection, inspected = s.submit('ROUTE', 'inspection')
    assert delivery.accepted and inspection.accepted
    for i, name in enumerate(['C', 'A', 'HOME'] + route + ['HOME'], 1):
        s.complete_navigation(i, name)
    assert s.wrapped_result(delivered).result.state == 'SUCCEEDED'
    outcome = s.wrapped_result(inspected).result
    assert outcome.state == 'SUCCEEDED'
    fields = dict(t.split('=', 1) for t in shlex.split(outcome.message) if '=' in t)
    assert fields['route'].split(',') == route
    images = [Path(fields[f'photo_{i}']) for i in range(len(route))]
    assert len(set(images)) == len(route)
    assert [path.parent.name for path in images] == route
    assert all(cv2.imread(str(path)) is not None for path in images)
    report = Path(fields['report']).read_text()
    visits = [line for line in report.splitlines() if line.startswith('Visit ') and ' photo: ' in line]
    assert visits == [f'Visit {i} {name} photo: {path}'
                      for i, (name, path) in enumerate(zip(route, images), 1)]
