import os
import signal
import subprocess
from pathlib import Path

import pytest
import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient, ActionServer, GoalResponse
from std_msgs.msg import Float32
from warehouse_mission_manager.action import Transport

A = (1.5, -0.55)
B = (-1.0, -0.5)
HOME = (-2.0, -0.5)


@pytest.fixture(scope="module")
def rig(tmp_path_factory):
    if os.environ.get("ROS_DOMAIN_ID", "0") in {"0", "77"}:
        pytest.skip("Choose a separate ROS test domain, for example ROS_DOMAIN_ID=96")
    rclpy.init()
    node = rclpy.create_node(f"lesson36_test_{os.getpid()}")
    battery = node.create_publisher(Float32, "/battery_percent", 10)
    battery_timer = node.create_timer(0.1, lambda: battery.publish(Float32(data=80.0)))
    namespace = f"/lesson36_test_{os.getpid()}"
    nav_action = namespace + "/navigate_to_pose"
    goals = []
    failures = set()
    once = set()
    reject = set()
    trace = []
    names = {A: 'A', B: 'B', HOME: 'HOME'}

    def drive(handle):
        pos = handle.request.pose.pose.position
        target = pos.x, pos.y
        if target in failures or target in once:
            once.discard(target)
            trace.append(names[target] + ' ABORTED')
            handle.abort()
        else:
            trace.append(names[target] + ' OK')
            handle.succeed()
        return NavigateToPose.Result()

    def accept(request):
        pos = request.pose.pose.position
        target = pos.x, pos.y
        goals.append(target)
        if target in reject:
            trace.append(names[target] + ' REJECTED')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    fake = ActionServer(node, NavigateToPose, nav_action, drive, goal_callback=accept)
    client = ActionClient(node, Transport, "/transport_task")
    pkg = "warehouse_mission_manager"
    exe = Path(get_package_prefix(pkg)) / "lib" / pkg / "transport_server"
    log = tmp_path_factory.mktemp("lesson36") / "transport.log"
    with log.open("w") as out, subprocess.Popen(
        [str(exe), "--ros-args", "-p", f"navigation_action:={nav_action}"],
        stdout=out, stderr=subprocess.STDOUT,
    ) as server:
        try:
            assert client.wait_for_server(timeout_sec=10), log.read_text()

            def wait(future):
                rclpy.spin_until_future_complete(node, future, timeout_sec=12)
                assert future.done(), log.read_text()
                return future.result()

            def run(task_id):
                msg = Transport.Goal(task_id=task_id, pickup_station="A", dropoff_station="B")
                handle = wait(client.send_goal_async(msg))
                assert handle.accepted
                result = wait(handle.get_result_async())
                assert result.result.task_id == task_id
                return result.status, result.result.state, result.result.message

            yield run, goals, failures, once, reject, trace, log
        finally:
            if server.poll() is None:
                server.send_signal(signal.SIGINT)
                try:
                    server.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    server.kill()
                    server.wait()
            node.destroy_timer(battery_timer)
            client.destroy()
            fake.destroy()
            node.destroy_node()
            rclpy.shutdown()


@pytest.mark.parametrize("name,mode,point,route,outcome", [
    ("GOOD", "none", A, [A, B, HOME], (GoalStatus.STATUS_SUCCEEDED, "SUCCEEDED", "RETURN_HOME delivered=true")),
    ("RETRY_DROPOFF", "once", B, [A, B, B, HOME], (GoalStatus.STATUS_SUCCEEDED, "SUCCEEDED", "RETURN_HOME delivered=true")),
    ("FAIL_HOME", "permanent", HOME, [A, B, HOME, HOME], (GoalStatus.STATUS_ABORTED, "FAILED", "RETURN_HOME delivered=true")),
    ("REJECT_PICKUP", "reject", A, [A], (GoalStatus.STATUS_ABORTED, "FAILED", "GO_PICKUP delivered=false")),
], ids=["normal", "dropoff_abort_once", "home_abort_twice", "pickup_rejected"])
def test_retry(rig, name, mode, point, route, outcome):
    run, goals, failures, once, reject, trace, log = rig
    for items in (goals, failures, once, reject, trace):
        items.clear()
    modes = {"permanent": failures, "once": once, "reject": reject}
    if mode in modes:
        modes[mode].add(point)
    actual = run(name)
    print(f"{name} {' / '.join(trace)} => {actual[1]} {actual[2]}")
    assert actual == outcome, log.read_text()
    assert goals == route
    events = log.read_text()
    expected_count = 0 if mode == "reject" else 1
    assert events.count(f"[{name}] SIM LOAD at A") == expected_count
    assert events.count(f"[{name}] SIM UNLOAD at B") == expected_count
