"""Lesson 19: run the real C++ tree against the installed station simulator."""

import os
import queue
import signal
import subprocess
import sys
import tempfile
import threading
import time

import rclpy
from std_msgs.msg import Float32


SCENARIOS = ("ready", "rejected", "unavailable", "timeout", "low", "interrupted")


def require(condition, message):
    if not condition:
        raise AssertionError(message)


class CapturedProcess:
    def __init__(self, args):
        self.process = subprocess.Popen(
            args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, bufsize=1,
        )
        self.events = queue.Queue()
        self.lines = []
        self.reader = threading.Thread(target=self.read, daemon=True)
        self.reader.start()

    def read(self):
        for line in self.process.stdout:
            self.events.put(line.rstrip())

    def output(self):
        while True:
            try:
                self.lines.append(self.events.get_nowait())
            except queue.Empty:
                return "\n".join(self.lines)

    def interrupt(self):
        require(self.process.poll() is None, "Node must remain alive until SIGINT")
        self.process.send_signal(signal.SIGINT)
        require(self.process.wait(timeout=5) == 0, "SIGINT exit must be clean")
        self.reader.join(timeout=1)
        require(not self.reader.is_alive(), "Output reader did not finish")
        self.output()

    def close(self):
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            try:
                self.process.wait(timeout=7)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=2)
        self.reader.join(timeout=1)
        self.process.stdout.close()


def run(binary, station_binary, scenario, navigation_binary):
    require(scenario in SCENARIOS, "Unknown scenario: " + scenario)
    with tempfile.TemporaryDirectory(prefix="bt-ros-service-") as log_dir:
        os.environ.update(
            ROS_LOG_DIR=log_dir, ROS_LOCALHOST_ONLY="1",
            ROS_DOMAIN_ID=str(191 + SCENARIOS.index(scenario)),
            RCUTILS_COLORIZED_OUTPUT="0",
            RCUTILS_CONSOLE_OUTPUT_FORMAT="[{severity}] [{time}] [{name}]: {message}",
        )
        rclpy.init(args=[])
        node = rclpy.create_node("station_test_" + scenario)
        publisher = node.create_publisher(Float32, "/battery_percent", 10)
        tree = None
        station = None
        navigation = None
        battery = 80.0
        next_publish = 0.0

        def wait_for(predicate, timeout, tree_alive=True):
            nonlocal next_publish
            deadline = time.monotonic() + timeout
            while True:
                if predicate():
                    return
                if tree is not None and tree_alive:
                    require(tree.process.poll() is None, "Tree process exited unexpectedly")
                require(station.process.poll() is None, "Station simulator exited unexpectedly")
                now = time.monotonic()
                require(now < deadline, "Timed out waiting for service behavior")
                if now >= next_publish:
                    publisher.publish(Float32(data=battery))
                    next_publish = now + 0.1
                rclpy.spin_once(node, timeout_sec=0.02)

        def observe(seconds):
            end = time.monotonic() + seconds
            wait_for(lambda: time.monotonic() >= end, seconds + 1)

        try:
            delayed = scenario in ("timeout", "low", "interrupted")
            args = [station_binary, "--ros-args",
                    "-r", "/battery_percent:=/fixture_battery",
                    "-p", "ready:=" + ("false" if scenario == "rejected" else "true"),
                    "-p", "delay_ms:=" + ("5000" if delayed else "0")]
            if scenario == "unavailable":
                args += ["-r", "/check_station:=/unavailable_station"]
            station = CapturedProcess(args)
            wait_for(lambda: "Mock station ready:" in station.output(), 8)
            if scenario == "ready":
                navigation = CapturedProcess([navigation_binary, "--ros-args",
                    "-r", "/battery_percent:=/navigation_battery",
                    "-r", "/check_station:=/navigation_station"])
                wait_for(lambda: "Mock navigation ready" in navigation.output(), 8)
            tree = CapturedProcess([binary])
            wait_for(lambda: "Station: checking..." in tree.output(), 8)

            if delayed:
                wait_for(lambda: "Received /check_station request" in station.output() and
                         "Station: request sent -> RUNNING" in tree.output(), 5)

            if scenario == "ready":
                wait_for(lambda: "Move: goal accepted" in tree.output(), 5)
                observe(1.2)
                text = tree.output()
                require("Station: station ready -> SUCCESS" in text,
                        "Station success response was not used")
                require(text.index("Station: station ready -> SUCCESS") <
                        text.index("Move: goal sent"), "Movement started before station approval")
                require(text.count("Station: request sent -> RUNNING") == 1,
                        "Service was requested again while moving")
                tree.interrupt()
                require(tree.output().count("Move: halted") == 1,
                        "Running movement must be cleaned up on exit")
            elif scenario == "interrupted":
                tree.interrupt()
                text = tree.output()
                require(text.count("Station: halted") == 1,
                        "Waiting service must be halted exactly once on exit")
                require("Move:" not in text and "Tree finished;" not in text,
                        "Interrupted service must not start movement or report completion")
                # Service cleanup does not cancel the external server operation.
                wait_for(lambda: "Reply: station ready" in station.output(), 7, tree_alive=False)
            else:
                if scenario == "low":
                    battery = 10.0
                wait_for(lambda: "Tree finished;" in tree.output(), 7)
                text = tree.output()
                reasons = {
                    "rejected": "Station: station occupied -> FAILURE",
                    "unavailable": "Station: service unavailable -> FAILURE",
                    "timeout": "Station: response timeout -> FAILURE",
                    "low": "Battery: 10.0% -> LOW",
                }
                require(reasons[scenario] in text, "Expected failure reason missing")
                require("Tree status: FAILURE" in text and "Move:" not in text,
                        "Failed station check must prevent movement")
                if scenario == "low":
                    require(text.count("Station: halted") == 1,
                            "Low battery must halt the pending service")
                    require("Station: response timeout" not in text,
                            "Low battery should interrupt before service timeout")
                if scenario in ("timeout", "unavailable"):
                    require(text.count("Battery: 80.0% -> OK") >= 4,
                            "Battery callbacks must continue during service wait")
                ticks = text.count("Tree status:")
                if delayed:
                    wait_for(lambda: "Reply: station ready" in station.output(), 7)
                battery = 80.0
                observe(1.2)
                require(tree.output().count("Tree status:") == ticks and
                        "Station: station ready -> SUCCESS" not in tree.output(),
                        "Late response or recovered battery restarted the failed tree")
                tree.interrupt()

            calls = station.output().count("Received /check_station request")
            require(calls == (0 if scenario == "unavailable" else 1),
                    "Unexpected service request count: " + str(calls))
            for line in tree.output().splitlines():
                if "Station:" in line or "Tree status: FAILURE" in line:
                    print(line)
            print("PASS:", scenario, "; actual service requests:", calls)
        except Exception:
            if tree is not None:
                print("Tree output:\n" + tree.output(), file=sys.stderr)
            if station is not None:
                print("Station output:\n" + station.output(), file=sys.stderr)
            raise
        finally:
            if tree is not None:
                tree.close()
            if station is not None:
                station.close()
            if navigation is not None:
                navigation.close()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    run(sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4])
