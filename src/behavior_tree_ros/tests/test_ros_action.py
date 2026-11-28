"""Lesson 20: real C++ BT, installed XML and installed navigation Action server."""

import os
import re
import sys
import tempfile
import time

import rclpy
from std_msgs.msg import Float32

from test_ros_service import CapturedProcess, require


SCENARIOS = ("success", "rejected", "aborted", "unavailable", "low", "timeout")


def run(binary, navigation_binary, scenario):
    require(scenario in SCENARIOS, "Unknown scenario")
    with tempfile.TemporaryDirectory(prefix="bt-ros-action-") as log_dir:
        os.environ.update(
            ROS_LOG_DIR=log_dir, ROS_LOCALHOST_ONLY="1",
            ROS_DOMAIN_ID=str(201 + SCENARIOS.index(scenario)),
            RCUTILS_COLORIZED_OUTPUT="0",
        )
        rclpy.init(args=[])
        node = rclpy.create_node("action_test_" + scenario)
        publisher = node.create_publisher(Float32, "/battery_percent", 10)
        tree = None
        navigation = None
        battery = 80.0
        next_publish = 0.0

        def wait_for(predicate, timeout):
            nonlocal next_publish
            deadline = time.monotonic() + timeout
            while not predicate():
                if tree is not None:
                    require(tree.process.poll() is None, "Tree exited unexpectedly")
                require(navigation.process.poll() is None, "Navigation server exited unexpectedly")
                now = time.monotonic()
                require(now < deadline, "Timed out waiting for Action behavior")
                if now >= next_publish:
                    publisher.publish(Float32(data=battery))
                    next_publish = now + 0.1
                rclpy.spin_once(node, timeout_sec=0.02)

        def observe(seconds):
            end = time.monotonic() + seconds
            wait_for(lambda: time.monotonic() >= end, seconds + 1)

        try:
            args = [navigation_binary, "--ros-args",
                    "-r", "/battery_percent:=/fixture_battery",
                    "-p", "accept_goal:=" + ("false" if scenario == "rejected" else "true"),
                    "-p", "succeed:=" + ("false" if scenario == "aborted" else "true"),
                    "-p", "step_seconds:=" + ("5.0" if scenario == "timeout" else "0.4")]
            if scenario == "unavailable":
                args += ["-p", "action_name:=/unavailable_navigation"]
            navigation = CapturedProcess(args)
            wait_for(lambda: "Mock navigation ready" in navigation.output(), 8)
            tree = CapturedProcess([binary])
            wait_for(lambda: "Station: station ready -> SUCCESS" in tree.output(), 8)

            started = time.monotonic()
            if scenario not in ("rejected", "unavailable"):
                wait_for(lambda: "Move: goal accepted" in tree.output(), 5)
                require("Tree status: SUCCESS" not in tree.output(),
                        "Acceptance must not be treated as completion")
                wait_for(lambda: "Move: distance remaining" in tree.output(), 7)
                if scenario == "low":
                    battery = 10.0

            wait_for(lambda: "Tree finished;" in tree.output(), 24)
            text = tree.output()
            statuses = re.findall(r"Tree status: (RUNNING|SUCCESS|FAILURE)", text)
            expected = "SUCCESS" if scenario == "success" else "FAILURE"
            require(statuses and statuses[-1] == expected, "Wrong final tree status")
            require(all(status == "RUNNING" for status in statuses[:-1]),
                    "Unexpected intermediate terminal status")
            require(text.count("Station: request sent -> RUNNING") == 1,
                    "Station must be checked once")

            if scenario == "unavailable":
                require("Move: navigation server unavailable" in text, "Missing unavailable error")
                require("Move: goal sent" not in text, "Should not send to an absent server")
            else:
                require(text.count("Move: goal sent (2, 3)") == 1, "Goal must be sent once")
                require(navigation.output().count("Goal: (2.0, 3.0)") == 1,
                        "Server must receive the intended goal exactly once")
                require(text.index("Station: station ready -> SUCCESS") < text.index("Move: goal sent"),
                        "Must approve station before sending navigation goal")

            if scenario in ("success", "aborted"):
                server_status = "SUCCEEDED" if scenario == "success" else "ABORTED"
                wait_for(lambda: "Navigation: " + server_status in navigation.output(), 2)
                require("Move: result -> " + expected in text, "Result callback was not used")
                require(text.index("Move: result -> " + expected) < text.index("Tree status: " + expected),
                        "Tree terminal status must follow Action result")
                require(text.count("Battery: 80.0% -> OK") == len(statuses),
                        "Battery must be checked every tick while Action runs")
                require("Move: halted" not in text, "Completed Action must not be halted")
            elif scenario == "rejected":
                require("Move: goal rejected" in text and "Move: goal accepted" not in text,
                        "Rejected goal must become FAILURE")
                require("distance remaining" not in text, "Rejected goal cannot execute")
            elif scenario in ("low", "timeout"):
                reason = "Battery: 10.0% -> LOW" if scenario == "low" else "Move: timeout -> FAILURE"
                require(reason in text and text.count("Move: halted") == 1,
                        "Failure must halt navigation once")
                require(text.index(reason) < text.index("Move: halted") < text.index("Tree status: FAILURE"),
                        "Wrong failure/halt order")
                wait_for(lambda: "Navigation: CANCELED" in navigation.output(), 4)
                require(navigation.output().count("Cancel request accepted") == 1,
                        "Remote server must receive exactly one cancel request")
                require("Navigation: SUCCEEDED" not in navigation.output(),
                        "Canceled navigation must not finish successfully")
                if scenario == "timeout":
                    require(18 <= time.monotonic() - started <= 24, "Expected approximately 20-second timeout")

            ticks = text.count("Tree status:")
            battery = 80.0
            observe(1.2)
            require(tree.output().count("Tree status:") == ticks, "Terminal tree was restarted")
            if scenario in ("low", "timeout"):
                require("Move: result -> SUCCESS" not in tree.output(), "Late result overrode cancellation")
            tree.interrupt()
            for line in tree.output().splitlines():
                if "Move:" in line or "Tree status: " + expected in line:
                    print(line)
            print("PASS:", scenario)
        except Exception:
            if tree is not None:
                print("Tree output:\n" + tree.output(), file=sys.stderr)
            if navigation is not None:
                print("Navigation output:\n" + navigation.output(), file=sys.stderr)
            raise
        finally:
            if tree is not None:
                tree.close()
            if navigation is not None:
                navigation.close()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    run(sys.argv[1], sys.argv[2], sys.argv[3])
