"""Lessons 17-18: real ROS messages, timer execution and SIGINT cleanup.

Each case has its own ROS domain and temporary logs. The learner's C++ and
installed XML are used without replacement or alteration.
"""

import os
import queue
import re
import signal
import subprocess
import sys
import tempfile
import threading
import time

import rclpy
from std_msgs.msg import Float32
from std_srvs.srv import Trigger
from test_ros_service import CapturedProcess


SCENARIOS = ("completed", "interrupted", "waiting", "low", "stale",
             "negative", "above100", "nan")


def require(condition, message):
    if not condition:
        raise AssertionError(message)


def run(binary, scenario, navigation_binary):
    require(scenario in SCENARIOS, "Unknown scenario: " + scenario)
    with tempfile.TemporaryDirectory(prefix="bt-ros-timer-") as log_dir:
        os.environ.update(
            ROS_LOG_DIR=log_dir, ROS_LOCALHOST_ONLY="1",
            ROS_DOMAIN_ID=str(171 + SCENARIOS.index(scenario)),
            RCUTILS_COLORIZED_OUTPUT="0",
            RCUTILS_CONSOLE_OUTPUT_FORMAT="[{severity}] [{time}] [{name}]: {message}",
        )
        rclpy.init(args=[])
        node = rclpy.create_node("battery_test_" + scenario)
        publisher = node.create_publisher(Float32, "/battery_percent", 10)
        station_calls = []

        def station_reply(request, response):
            station_calls.append(time.monotonic())
            response.success = True
            response.message = "station ready"
            return response

        station_service = node.create_service(Trigger, "/check_station", station_reply)
        navigation = CapturedProcess([navigation_binary, "--ros-args",
            "-r", "/battery_percent:=/fixture_battery",
            "-r", "/check_station:=/fixture_station"])
        process = subprocess.Popen(
            [binary], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, bufsize=1, env=os.environ.copy(),
        )
        events = queue.Queue()
        lines = []
        battery_value = None
        next_publish = 0.0

        def read_output():
            for line in process.stdout:
                events.put(line.rstrip())
            events.put(None)

        reader = threading.Thread(target=read_output, daemon=True)
        reader.start()

        def drain():
            while True:
                try:
                    line = events.get_nowait()
                except queue.Empty:
                    break
                if line is not None:
                    lines.append(line)

        def output():
            drain()
            return "\n".join(lines)

        def pump_until(predicate, timeout):
            nonlocal next_publish
            deadline = time.monotonic() + timeout
            while True:
                drain()
                if predicate():
                    return
                require(process.poll() is None, "Program exited unexpectedly")
                now = time.monotonic()
                require(now < deadline, "Timed out waiting for expected ROS behavior")
                if battery_value is not None and now >= next_publish:
                    publisher.publish(Float32(data=battery_value))
                    next_publish = now + 0.1
                rclpy.spin_once(node, timeout_sec=0.02)

        def observe(seconds):
            end = time.monotonic() + seconds
            pump_until(lambda: time.monotonic() >= end, seconds + 1)

        def stop():
            require(process.poll() is None, "Node should remain alive until SIGINT")
            process.send_signal(signal.SIGINT)
            require(process.wait(timeout=4) == 0, "SIGINT should allow a clean exit")
            reader.join(timeout=1)
            require(not reader.is_alive(), "Output reader did not finish")
            drain()

        try:
            pump_until(lambda: "Mock navigation ready" in navigation.output(), 8)
            pump_until(lambda: publisher.get_subscription_count() >= 1, 8)
            pump_until(lambda: any(name == "behavior_tree_runner"
                                  for name, _ in node.get_node_names_and_namespaces()), 5)
            pump_until(lambda: "Waiting for battery..." in output(), 3)
            require("Move:" not in output() and "Tree status:" not in output(),
                    "Tree must wait for its first battery sample")

            if scenario == "waiting":
                observe(3.5)
                require("Move:" not in output() and "Tree status:" not in output(),
                        "No battery sample must not start or fail the tree")
                stop()
                require("Move: halted" not in output(), "Idle movement must not be halted")
                print("PASS: waiting; no movement before the first message, clean exit")
                return

            invalid_values = {"negative": -1.0, "above100": 101.0, "nan": float("nan")}
            battery_value = invalid_values.get(scenario, 80.0)
            if scenario not in invalid_values:
                pump_until(lambda: "Move: goal accepted" in output() and
                           "Tree status: RUNNING" in output(), 7)

            stale_started = None
            if scenario == "low":
                battery_value = 10.0
            elif scenario == "stale":
                battery_value = None
                stale_started = time.monotonic()
            elif scenario == "interrupted":
                stop()
                text = output()
                require(text.count("Move: halted") == 1,
                        "Interrupted movement must be halted exactly once")
                require("Tree finished;" not in text and "Tree status: SUCCESS" not in text,
                        "Cancellation must not be reported as completion")
                print("PASS: interrupted; RUNNING -> SIGINT -> onHalted once -> exit 0")
                return

            pump_until(lambda: "Tree finished;" in output(), 16 if scenario == "completed" else 6)
            if stale_started is not None:
                elapsed = time.monotonic() - stale_started
                require(2.8 <= elapsed <= 5.5,
                        "Expected stale detection after ~3 s, got " + str(elapsed))
                print("Message silence before stop (seconds):", round(elapsed, 3))

            before = output().count("Tree status:")
            # Continue healthy messages after terminal status: the timer must stay cancelled.
            battery_value = 80.0
            observe(1.2)
            require(output().count("Tree status:") == before,
                    "Timer continued ticking after terminal status")
            stop()

            text = output()
            statuses = re.findall(r"Tree status: (RUNNING|SUCCESS|FAILURE)", text)
            require(text.count("Tree finished;") == 1, "Completion must be logged once")
            if scenario == "completed":
                require(len(statuses) >= 3 and statuses[-1] == "SUCCESS" and
                        all(status == "RUNNING" for status in statuses[:-1]),
                        "Unexpected timer status sequence: " + repr(statuses))
                require(len(station_calls) == 1 and
                        text.count("Station: request sent -> RUNNING") == 1,
                        "Station must be checked once, not on every movement tick")
                require(text.count("Move: goal sent (2, 3)") == 1,
                        "Movement must start exactly once")
                distances = [float(value) for value in re.findall(r"distance remaining = ([\d.]+)", text)]
                require(len(distances) >= 2 and distances[-1] == 0.0 and
                        all(a > b for a, b in zip(distances, distances[1:])),
                        "Expected decreasing Action feedback ending at zero")
                require("Move: result -> SUCCESS" in text and
                        "Navigation: SUCCEEDED" in navigation.output(),
                        "Tree must use the navigation result")
                require(text.count("Battery: 80.0% -> OK") == len(statuses),
                        "Battery must be rechecked on every tree tick")
                require("Move: halted" not in text,
                        "Completed movement should not receive onHalted")
                timestamps = []
                for line in lines:
                    if "Tree status:" in line:
                        match = re.search(r"\[(\d+\.\d+)\]", line)
                        require(match is not None, "ROS timestamp missing")
                        timestamps.append(float(match.group(1)))
                intervals = [b - a for a, b in zip(timestamps, timestamps[1:])]
                require(all(0.35 <= delta <= 2.0 for delta in intervals),
                        "Expected ~0.5 s timer intervals: " + repr(intervals))
                print("Timer intervals min/max (seconds):", min(intervals), max(intervals))
            else:
                require(statuses[-1] == "FAILURE" and "SUCCESS" not in statuses,
                        "Expected tree FAILURE")
                if scenario in invalid_values:
                    require(statuses == ["FAILURE"], "Invalid input must fail on the first tick")
                    require("Invalid battery value -> FAILURE" in text,
                            "Invalid battery value was not rejected")
                    require("Move:" not in text, "Invalid input must prevent movement")
                else:
                    require("RUNNING" in statuses, "Movement must start before failure")
                    require(text.count("Move: goal accepted") == 1 and
                            text.count("Move: halted") == 1,
                            "Running movement must start and halt exactly once")
                    reason = ("Battery: 10.0% -> LOW" if scenario == "low"
                              else "Battery data stale -> FAILURE")
                    require(reason in text, "Expected failure reason missing")
                    require(text.index(reason) < text.index("Move: halted") <
                            text.index("Tree status: FAILURE"), "Unexpected halt sequence")
                    require("Navigation: CANCELED" in navigation.output(),
                            "Battery failure must cancel remote navigation")
                    for line in lines:
                        if reason in line or "Move: halted" in line or "Tree status: FAILURE" in line:
                            print(line)
            print("PASS:", scenario)
        except Exception:
            print("Captured program output:\n" + output(), file=sys.stderr)
            raise
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=2)
            reader.join(timeout=1)
            process.stdout.close()
            navigation.close()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    run(sys.argv[1], sys.argv[2], sys.argv[3])
