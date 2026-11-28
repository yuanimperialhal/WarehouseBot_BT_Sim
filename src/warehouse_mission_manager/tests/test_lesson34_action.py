"""Regression tests for the lesson-34 simulated Action server and the CLI."""
from pathlib import Path
import signal
import subprocess
import uuid

import pytest
import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
from rclpy.action import ActionClient
from warehouse_mission_manager.action import Transport


PKG = "warehouse_mission_manager"


def executable(name):
    return Path(get_package_prefix(PKG)) / "lib" / PKG / name


class Probe:
    def __init__(self, node, name, log_path):
        self.node = node
        self.client = ActionClient(node, Transport, name)
        self.log_path = log_path

    def wait(self, future, seconds):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=seconds)
        assert future.done(), f"timeout after {seconds}s; {self.log_path.read_text()}"
        return future.result()

    def send(self, task_id, pickup="A", dropoff="B"):
        goal = Transport.Goal(task_id=task_id, pickup_station=pickup, dropoff_station=dropoff)
        feedback = []
        future = self.client.send_goal_async(
            goal, feedback_callback=lambda msg: feedback.append(
                (msg.feedback.task_id, msg.feedback.state)))
        return self.wait(future, 5), feedback

    def successful_result(self, handle, task_id):
        assert handle.accepted
        reply = self.wait(handle.get_result_async(), 12)
        assert reply.status == GoalStatus.STATUS_SUCCEEDED
        assert (reply.result.task_id, reply.result.state) == (task_id, "SUCCEEDED")


@pytest.fixture
def probe(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", "146")
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path))
    action_name = "/lesson34_" + uuid.uuid4().hex
    log_path = tmp_path / "server.log"
    rclpy.init()
    try:
        node = rclpy.create_node("lesson34_test_client")
        try:
            with log_path.open("w") as log:
                args = [executable("transport_server"), "--ros-args"]
                # Humble remaps the concrete service/topic endpoints of an Action.
                for suffix in ("send_goal", "get_result", "cancel_goal", "feedback", "status"):
                    args.extend(["-r", f"/transport_task/_action/{suffix}:={action_name}/_action/{suffix}"])
                server = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT)
                try:
                    p = Probe(node, action_name, log_path)
                    assert p.client.wait_for_server(timeout_sec=12), log_path.read_text()
                    yield p
                finally:
                    if server.poll() is None:
                        server.send_signal(signal.SIGINT)
                    try:
                        server.wait(timeout=4)
                    except subprocess.TimeoutExpired:
                        server.kill()
                        server.wait()
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()


def test_duplicate_clients_share_one_execution(probe):
    first, feedback = probe.send("D")
    duplicate, duplicate_feedback = probe.send("D")
    assert first.accepted and duplicate.accepted
    probe.successful_result(first, "D")
    probe.successful_result(duplicate, "D")
    assert ("D", "RUNNING") in feedback
    assert ("D", "RUNNING") in duplicate_feedback
    again, _ = probe.send("D")
    probe.successful_result(again, "D")
    log = probe.log_path.read_text()
    assert "EXISTING D RUNNING" in log and "EXISTING D SUCCEEDED" in log
    assert log.count("SIM START D") == 1


def test_fifo(probe):
    requests = [probe.send(task) for task in ("FIRST", "SECOND", "THIRD")]
    for (handle, _), task in zip(requests, ("FIRST", "SECOND", "THIRD")):
        probe.successful_result(handle, task)
    for (_, feedback), task in zip(requests[1:], ("SECOND", "THIRD")):
        states = [state for received_id, state in feedback if received_id == task]
        assert states.index("QUEUED") < states.index("RUNNING")
    log = probe.log_path.read_text()
    assert log.index("FINISHED FIRST SUCCEEDED") < log.index("SIM START SECOND")
    assert log.index("FINISHED SECOND SUCCEEDED") < log.index("SIM START THIRD")


def test_full_queue_and_retry(probe):
    active, _ = probe.send("ACTIVE")
    assert active.accepted
    waiting = [probe.send(f"W{i}")[0] for i in range(5)]
    assert all(handle.accepted for handle in waiting)
    assert probe.send("W4")[0].accepted  # A queued duplicate still gets a handle.
    assert not probe.send("RETRY")[0].accepted
    assert "QUEUE_FULL RETRY" in probe.log_path.read_text()
    probe.successful_result(active, "ACTIVE")
    assert probe.send("RETRY")[0].accepted
    assert "ACCEPTED RETRY QUEUED" in probe.log_path.read_text()


def test_conflicting_id(probe):
    assert probe.send("CONFLICT")[0].accepted
    assert not probe.send("CONFLICT", "B", "A")[0].accepted
    assert "ID_CONFLICT CONFLICT" in probe.log_path.read_text()


@pytest.mark.parametrize("task,pickup,dropoff", [
    ("  ", "A", "B"), ("BAD_FROM", "X", "B"), ("BAD_TO", "A", "X"),
    ("SAME", "B", "B"),
])
def test_invalid_goal(probe, task, pickup, dropoff):
    assert not probe.send(task, pickup, dropoff)[0].accepted
    assert "INVALID_TASK" in probe.log_path.read_text()
    if task.strip():
        assert probe.send(task, "A", "B")[0].accepted


def test_old_finish_cannot_end_new_task():
    commands = [
        "submit OLD A B", "submit NEW B A", "finish OLD ok",
        "finish OLD ok", "status NEW", "finish NEW fail", "submit NEW B A", "quit",
    ]
    reply = subprocess.run(
        [executable("mission_manager")], input="\n".join(commands) + "\n",
        text=True, capture_output=True, check=True, timeout=5)
    assert "NOT_ACTIVE OLD\nactive=NEW waiting=0" in reply.stdout
    assert "NEW RUNNING\nactive=NEW waiting=0" in reply.stdout
    assert "FINISHED NEW FAILED\nactive=NONE waiting=0" in reply.stdout
    assert "EXISTING NEW FAILED" in reply.stdout
