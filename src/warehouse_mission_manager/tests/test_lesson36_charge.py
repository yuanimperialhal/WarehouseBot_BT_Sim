"""Lesson 36. Drive Nav2, battery telemetry, and the station's ROS parameter service independently."""
import os
import signal
import subprocess
import time
from contextlib import ExitStack
from pathlib import Path

import pytest
import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
from nav2_msgs.action import NavigateToPose
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.task import Future
from std_msgs.msg import Float32
from warehouse_mission_manager.action import Transport


NAMES = {(1.5, -0.55): "A", (-1.0, -0.5): "B", (-2.0, -0.5): "HOME"}


class Station:
    """Record every goal. The test controls when Nav2 replies and when the sensor reports 100%."""

    def __init__(self, log_path, external_station):
        self.node = rclpy.create_node("lesson36_charge_observer" if external_station else "mock_station")
        self.node.declare_parameter("battery_percent", 80.0)
        self.reading = None
        self.deny_charge = False
        self.trace = []
        self.goals = []
        self.charge_requests = []
        self.steps = []
        self.log_path = log_path
        self.samples = []
        if external_station:
            self.battery_sub = self.node.create_subscription(
                Float32, "/battery_percent", lambda msg: self.samples.append(msg.data), 10)
        else:
            self.battery = self.node.create_publisher(Float32, "/battery_percent", 10)
            self.timer = self.node.create_timer(0.1, self.publish)
            self.node.add_on_set_parameters_callback(self.on_parameters)
        group = ReentrantCallbackGroup()
        self.nav_name = "/lesson36_power_test/navigate_to_pose"
        self.nav = ActionServer(self.node, NavigateToPose, self.nav_name, self.drive,
                                cancel_callback=self.cancel, callback_group=group)
        self.client = ActionClient(self.node, Transport, "/transport_task")
        self.result = None

    def publish(self):
        if self.reading is not None:
            self.battery.publish(Float32(data=self.reading))

    def on_parameters(self, parameters):
        for p in parameters:
            if p.name == "battery_percent":
                self.charge_requests.append(p.value)
                self.trace.append(f"charge request {p.value:g}%")
        return SetParametersResult(successful=not self.deny_charge, reason="simulated station")

    async def drive(self, handle):
        pos = handle.request.pose.pose.position
        name = NAMES[(round(pos.x, 3), round(pos.y, 3))]
        done = Future()
        self.goals.append((name, handle, done))
        self.trace.append(f"go {name}")
        await done
        return NavigateToPose.Result()

    def cancel(self, handle):
        self.trace.append("cancel accepted")
        return CancelResponse.ACCEPT

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def until(self, predicate, seconds=8):
        end = time.monotonic() + seconds
        while not predicate() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        assert predicate(), f"{self.trace}\nsteps={self.steps}\n{self.log_path.read_text()}"

    def begin(self, name):
        self.task = name
        msg = Transport.Goal(task_id=name, pickup_station="A", dropoff_station="B")
        future = self.client.send_goal_async(msg, feedback_callback=lambda msg:
                                              self.steps.append(msg.feedback.step))
        self.until(future.done)
        handle = future.result()
        assert handle.accepted
        self.result = handle.get_result_async()

    def goal(self, number, name):
        self.until(lambda: len(self.goals) >= number)
        actual, handle, done = self.goals[number - 1]
        assert actual == name, self.trace
        return handle, done

    def finish(self, number, name, result="succeed"):
        handle, done = self.goal(number, name)
        getattr(handle, result)()
        done.set_result(None)
        self.trace.append(f"{name} {result}")

    def confirm_charge(self):
        self.until(lambda: bool(self.charge_requests))
        assert self.charge_requests == [100.0]
        self.reading = 100.0
        self.trace.append("sensor 100%")

    def expect_success(self):
        self.until(self.result.done)
        reply = self.result.result()
        assert reply.status == GoalStatus.STATUS_SUCCEEDED
        assert (reply.result.state, reply.result.message) == ("SUCCEEDED", "RETURN_HOME delivered=true")
        text = self.log_path.read_text()
        assert text.count(f"[{self.task}] SIM LOAD at A") == 1
        assert text.count(f"[{self.task}] SIM UNLOAD at B") == 1
        self.trace.append("one load, one unload, SUCCEEDED")
        print(" -> ".join(self.trace))


def stop_process(proc):
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


@pytest.fixture
def station(tmp_path, request):
    if os.environ.get("ROS_DOMAIN_ID", "0") in {"0", "77"}:
        pytest.skip("Run in an isolated test domain, e.g. ROS_DOMAIN_ID=96")
    rclpy.init()
    external = getattr(request, "param", "") == "warehouse"
    rig = Station(tmp_path / "transport.log", external)
    prefix = Path(get_package_prefix("warehouse_mission_manager"))
    exe = prefix / "lib/warehouse_mission_manager/transport_server"
    with ExitStack() as processes:
        stream = processes.enter_context(rig.log_path.open("w"))
        if external:
            station_exe = Path(get_package_prefix("behavior_tree_ros")) / "lib/behavior_tree_ros/mock_station"
            station_log = processes.enter_context((tmp_path / "station.log").open("w"))
            real = subprocess.Popen([str(station_exe), "--ros-args", "-p", "battery_percent:=12.0"],
                                    stdout=station_log, stderr=subprocess.STDOUT)
            processes.callback(stop_process, real)
            rig.until(lambda: bool(rig.samples))
        proc = subprocess.Popen([str(exe), "--ros-args", "-p", f"navigation_action:={rig.nav_name}"],
                                stdout=stream, stderr=subprocess.STDOUT)
        try:
            assert rig.client.wait_for_server(timeout_sec=10)
            if not external:
                rig.until(lambda: rig.battery.get_subscription_count() > 0)
            yield rig
        finally:
            stop_process(proc)
            for name, handle, done in rig.goals:
                if not done.done():
                    if handle.is_cancel_requested:
                        handle.canceled()
                    elif handle.is_active:
                        handle.abort()
                    done.set_result(None)
            rig.spin_for(0.15)
            rig.nav.destroy()
            rig.client.destroy()
            rig.node.destroy_node()
            rclpy.shutdown()


def test_low_during_dropoff(station):
    s = station
    s.reading = 80.0
    s.begin("LOW_B")
    s.finish(1, "A")
    handle, _ = s.goal(2, "B")
    s.reading = 12.0
    s.until(lambda: handle.is_cancel_requested)
    s.until(lambda: "CHECK_NAV_STOP" in s.steps, seconds=6)
    assert len(s.goals) == 2
    s.finish(2, "B", "canceled")
    s.goal(3, "HOME")
    assert not s.charge_requests
    s.finish(3, "HOME")
    s.until(lambda: bool(s.charge_requests))
    s.reading = 80.0
    s.spin_for(1.15)
    assert len(s.goals) == 3
    assert not s.result.done()
    s.confirm_charge()
    s.finish(4, "B")
    s.finish(5, "HOME")
    s.expect_success()


def test_low_before_pickup(station):
    s = station
    s.reading = 10.0
    s.begin("LOW_BEFORE_PICKUP")
    s.finish(1, "HOME")
    s.confirm_charge()
    s.finish(2, "A")
    s.finish(3, "B")
    s.finish(4, "HOME")
    s.expect_success()


def test_low_after_delivery(station):
    s = station
    s.reading = 70.0
    s.begin("LOW_AFTER_DROP")
    s.finish(1, "A")
    s.finish(2, "B")
    handle, _ = s.goal(3, "HOME")
    s.reading = 10.0
    s.spin_for(1.2)
    if handle.is_cancel_requested:
        s.finish(3, "HOME", "canceled")
        s.finish(4, "HOME")
    else:
        s.finish(3, "HOME")
    s.confirm_charge()
    count = len(s.goals)
    s.expect_success()
    assert len(s.goals) == count


def test_missing_invalid_stale_and_twenty(station):
    s = station
    s.begin("BAD_DATA")
    s.spin_for(1.1)
    assert not s.goals
    for bad in (float("nan"), 105.0, -1.0):
        s.reading = bad
        s.spin_for(0.65)
        assert not s.goals and not s.charge_requests
    s.reading = 20.0
    handle, _ = s.goal(1, "A")
    s.reading = None
    s.until(lambda: handle.is_cancel_requested, seconds=6)
    s.finish(1, "A", "canceled")
    s.spin_for(1.2)
    assert len(s.goals) == 1 and not s.charge_requests
    print("missing/invalid readings held; 20% allowed A; stale readings canceled A and held")


def test_failed_home_never_charges(station):
    s = station
    s.reading = 10.0
    s.begin("CANNOT_GO_HOME")
    s.finish(1, "HOME", "abort")
    s.finish(2, "HOME", "abort")
    s.until(s.result.done)
    reply = s.result.result()
    assert reply.status == GoalStatus.STATUS_ABORTED
    assert reply.result.message == "LOW_BATTERY_HOME_FAILED delivered=false"
    assert not s.charge_requests
    assert [goal[0] for goal in s.goals] == ["HOME", "HOME"]
    print(" -> ".join(s.trace), "; no charge, no delivery")

@pytest.mark.parametrize("station", ["warehouse"], indirect=True)
def test_real_warehouse_station(station):
    s = station
    assert s.samples[-1] == 12.0
    s.begin("REAL_STATION_LOW")
    s.goal(1, "HOME")
    assert max(s.samples) == 12.0
    s.finish(1, "HOME")
    s.until(lambda: s.samples[-1] == 100.0)
    s.trace.append("warehouse mock_station sensor 12% -> 100%")
    s.finish(2, "A")
    s.finish(3, "B")
    s.finish(4, "HOME")
    s.expect_success()


def test_explicit_charge_refusal(station):
    s = station
    s.reading = 12.0
    s.deny_charge = True
    s.begin("NO_CHARGE")
    s.finish(1, "HOME")
    s.until(s.result.done)
    reply = s.result.result()
    assert reply.status == GoalStatus.STATUS_ABORTED
    assert reply.result.message == "CHARGE_REFUSED delivered=false"
    s.spin_for(0.7)
    assert s.charge_requests == [100.0]
    assert len(s.goals) == 1
    print(" -> ".join(s.trace), "-> CHARGE_REFUSED, no dispatch")

    s.reading = 100.0
    s.begin("HELD_UNTIL_CHECK")
    s.until(lambda: "CHECK_ROBOT" in s.steps)
    assert len(s.goals) == 1 and not s.result.done()


def test_new_order_gets_fresh_charge_budget(station):
    s = station
    next_goal = 1
    for task in ("LOW_FIRST", "LOW_SECOND"):
        s.reading = 10.0
        s.charge_requests.clear()
        s.spin_for(0.3)
        s.begin(task)
        s.finish(next_goal, "HOME")
        s.confirm_charge()
        s.finish(next_goal + 1, "A")
        s.finish(next_goal + 2, "B")
        s.finish(next_goal + 3, "HOME")
        s.expect_success()
        next_goal += 4

def test_second_low_on_same_leg(station):
    s = station
    s.reading = 10.0
    s.begin("TWO_LOWS")
    s.finish(1, "HOME")
    s.confirm_charge()
    handle, _ = s.goal(2, "A")
    s.reading = 15.0
    s.until(lambda: handle.is_cancel_requested)
    s.spin_for(1.1)
    assert len(s.goals) == 2 and not s.result.done()
    s.finish(2, "A", "canceled")
    s.until(s.result.done)
    reply = s.result.result()
    assert reply.status == GoalStatus.STATUS_ABORTED
    assert reply.result.message == "LOW_BATTERY_AGAIN delivered=false"
    assert s.charge_requests == [100.0]
    assert len(s.goals) == 2


def test_failed_resumed_delivery_blocks_new_load(station):
    s = station
    s.reading = 80.0
    s.begin("CARGO_ON_BOARD")
    s.finish(1, "A")
    handle, _ = s.goal(2, "B")
    s.reading = 12.0
    s.until(lambda: handle.is_cancel_requested)
    s.finish(2, "B", "canceled")
    s.finish(3, "HOME")
    s.confirm_charge()
    s.finish(4, "B", "abort")
    s.finish(5, "B", "abort")
    s.until(s.result.done)
    reply = s.result.result()
    assert reply.status == GoalStatus.STATUS_ABORTED
    assert reply.result.message == "GO_DROPOFF delivered=false"
    s.reading = 100.0
    s.begin("NEW_WHILE_LOADED")
    s.until(lambda: "CHECK_ROBOT" in s.steps)
    assert not s.result.done() and len(s.goals) == 5
    history = s.log_path.read_text()
    assert history.count("SIM LOAD at") == 1 and "SIM UNLOAD at" not in history
    print(" -> ".join(s.trace), "-> cargo still aboard, next order held")


@pytest.mark.parametrize("interruption", ["low", "stale"])
def test_abort_retry_survives_interruption(station, interruption):
    s = station
    s.reading = 80.0
    s.begin("RETRY_INTERRUPTED_" + interruption)
    s.finish(1, "A")
    s.finish(2, "B", "abort")
    handle, _ = s.goal(3, "B")  # B 已经用掉唯一一次 ABORTED 重试。
    s.reading = 12.0 if interruption == "low" else None
    s.until(lambda: handle.is_cancel_requested)
    s.finish(3, "B", "canceled")

    if interruption == "low":
        s.finish(4, "HOME", "abort")  # 充电返航段有自己独立的重试机会。
        s.finish(5, "HOME")
        s.confirm_charge()
        resumed_goal = 6
    else:
        s.reading = 80.0
        resumed_goal = 4
    s.finish(resumed_goal, "B", "abort")
    s.until(lambda: s.result.done() or len(s.goals) > resumed_goal)
    assert s.result.done(), "Unexpected extra retry: " + " -> ".join(s.trace)
    reply = s.result.result()
    assert reply.status == GoalStatus.STATUS_ABORTED
    assert reply.result.message == "GO_DROPOFF delivered=false"
    assert len(s.goals) == resumed_goal
    print(" -> ".join(s.trace), "-> previous B retry budget preserved")


def test_abort_retry_resets_for_next_order(station):
    s = station
    s.reading = 80.0
    for offset, name in [(0, "FIRST_RETRY"), (4, "SECOND_RETRY")]:
        s.begin(name)
        s.finish(offset + 1, "A")
        s.finish(offset + 2, "B", "abort")
        s.finish(offset + 3, "B")
        s.finish(offset + 4, "HOME")
        s.expect_success()
