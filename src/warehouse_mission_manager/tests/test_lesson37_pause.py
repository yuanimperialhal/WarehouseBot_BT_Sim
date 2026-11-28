"""第 37 课。在受控 Nav2 上观察同一张订单如何暂停、停稳、继续。"""
import pytest
from action_msgs.msg import GoalStatus
from rclpy.action import GoalResponse
from rclpy.task import Future
from warehouse_mission_manager.action import Transport
from warehouse_mission_manager.srv import SetTransportPaused

from test_lesson36_charge import station


@pytest.fixture
def control(station):
    client = station.node.create_client(SetTransportPaused, "/set_transport_paused")
    assert client.wait_for_service(timeout_sec=8)

    def set_paused(task_id, paused):
        future = client.call_async(SetTransportPaused.Request(task_id=task_id, paused=paused))
        station.until(future.done)
        response = future.result()
        return response.success, response.message

    try:
        yield set_paused
    finally:
        station.node.destroy_client(client)


def submit(s, task_id, feedback):
    def observe(msg):
        feedback.append((msg.feedback.state, msg.feedback.step))
        s.steps.append(msg.feedback.step)

    order = Transport.Goal(task_id=task_id, pickup_station="A", dropoff_station="B")
    future = s.client.send_goal_async(order, feedback_callback=observe)
    s.until(future.done)
    handle = future.result()
    assert handle.accepted
    return handle.get_result_async()


def test_pause_during_dropoff(station, control):
    s = station
    s.reading = 80.0
    feedback = []
    s.task = "PAUSE_B"
    s.result = submit(s, s.task, feedback)
    s.finish(1, "A")
    old_goal, _ = s.goal(2, "B")

    assert control(s.task, True) == (True, "PAUSING")
    s.until(lambda: old_goal.is_cancel_requested)
    assert control(s.task, True) == (True, "PAUSING")
    assert not control(s.task, False)[0]
    s.until(lambda: ("PAUSING", "CHECK_NAV_STOP") in feedback, seconds=6)
    assert not s.result.done() and len(s.goals) == 2
    assert s.trace.count("cancel accepted") == 1
    s.trace.append("PAUSING; early resume refused")

    s.finish(2, "B", "canceled")
    s.until(lambda: any(state == "PAUSED" for state, _ in feedback))
    assert control(s.task, True) == (True, "PAUSED")
    s.spin_for(0.7)
    assert len(s.goals) == 2 and not s.result.done()
    s.trace.append("PAUSED")

    assert control(s.task, False) == (True, "RUNNING")
    assert control(s.task, False) == (True, "RUNNING")
    s.trace.append("resume")
    s.finish(3, "B")
    s.finish(4, "HOME")
    s.expect_success()
    assert not control(s.task, True)[0]


def test_wrong_and_queued_orders_do_not_stop_active_order(station, control):
    s = station
    s.reading = 80.0
    s.begin("FIRST")
    active_goal, _ = s.goal(1, "A")
    queued_feedback = []
    queued = submit(s, "SECOND", queued_feedback)
    s.until(lambda: any(state == "QUEUED" for state, _ in queued_feedback))
    for task_id in ("", "UNKNOWN", "SECOND"):
        assert not control(task_id, True)[0]
        assert not control(task_id, False)[0]
    assert not active_goal.is_cancel_requested
    assert control("FIRST", True) == (True, "PAUSING")
    s.until(lambda: active_goal.is_cancel_requested)
    s.finish(1, "A", "canceled")
    s.spin_for(0.7)
    assert not queued.done() and len(s.goals) == 1
    assert queued_feedback[-1][0] == "QUEUED"
    assert not control("SECOND", False)[0]
    assert control("FIRST", False) == (True, "RUNNING")
    s.finish(2, "A")
    s.finish(3, "B")
    s.finish(4, "HOME")
    s.expect_success()
    s.finish(5, "A")
    s.finish(6, "B")
    s.finish(7, "HOME")
    s.until(queued.done)
    assert queued.result().status == GoalStatus.STATUS_SUCCEEDED


def test_pause_keeps_consumed_retry(station, control):
    s = station
    s.reading = 80.0
    s.begin("RETRY_PAUSED")
    s.finish(1, "A")
    s.finish(2, "B", "abort")
    retry, _ = s.goal(3, "B")
    assert control(s.task, True)[0]
    s.until(lambda: retry.is_cancel_requested)
    s.finish(3, "B", "canceled")
    s.spin_for(0.65)
    assert control(s.task, False) == (True, "RUNNING")
    s.finish(4, "B", "abort")
    s.until(lambda: s.result.done() or len(s.goals) > 4)
    assert s.result.done(), s.trace
    reply = s.result.result()
    assert reply.status == GoalStatus.STATUS_ABORTED
    assert reply.result.message == "GO_DROPOFF delivered=false"
    assert len(s.goals) == 4 and not s.charge_requests


def test_low_battery_while_paused_returns_home_on_resume(station, control):
    s = station
    s.reading = 80.0
    s.begin("PAUSED_LOW")
    s.finish(1, "A")
    b, _ = s.goal(2, "B")
    assert control(s.task, True)[0]
    s.until(lambda: b.is_cancel_requested)
    s.finish(2, "B", "canceled")
    s.reading = 12.0
    s.spin_for(1.0)
    assert len(s.goals) == 2 and not s.charge_requests
    assert control(s.task, False) == (True, "RUNNING")
    s.finish(3, "HOME")
    s.confirm_charge()
    s.finish(4, "B")
    s.finish(5, "HOME")
    s.expect_success()


def test_pause_during_charging_sends_no_duplicate_request(station, control):
    s = station
    s.reading = 12.0
    s.begin("PAUSED_AT_CHARGER")
    s.finish(1, "HOME")
    s.until(lambda: bool(s.charge_requests))
    assert control(s.task, True) == (True, "PAUSED")
    s.confirm_charge()
    s.spin_for(1.0)
    assert len(s.goals) == 1 and s.charge_requests == [100.0]
    assert control(s.task, False) == (True, "RUNNING")
    s.finish(2, "A")
    s.finish(3, "B")
    s.finish(4, "HOME")
    s.expect_success()
    assert s.charge_requests == [100.0]


def test_pause_before_nav2_accepts_goal(station, control):
    s = station
    gate = Future()
    pending = []

    async def accept_later(request):
        pending.append(request)
        await gate
        return GoalResponse.ACCEPT

    s.nav.register_goal_callback(accept_later)
    s.reading = 80.0
    s.begin("LATE_NAV_REPLY")
    try:
        s.until(lambda: bool(pending))
        assert not s.goals
        assert control(s.task, True) == (True, "PAUSING")
        assert not control(s.task, False)[0]
    finally:
        gate.set_result(None)

    old_goal, _ = s.goal(1, "A")
    s.until(lambda: old_goal.is_cancel_requested)
    s.finish(1, "A", "canceled")
    s.spin_for(0.65)
    assert control(s.task, False) == (True, "RUNNING")
    s.finish(2, "A")
    s.finish(3, "B")
    s.finish(4, "HOME")
    s.expect_success()
