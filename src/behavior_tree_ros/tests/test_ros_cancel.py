"""Lesson 21: process signals, cancel replies, terminal results and bounded exit."""

import os
import signal
import sys
import tempfile
import time

from test_ros_service import CapturedProcess, require


SCENARIOS = ("confirmed", "rejected", "timeout", "late_accept", "late_success", "sigterm")


def run(binary, navigation_binary, scenario):
    require(scenario in SCENARIOS, "Unknown scenario")
    with tempfile.TemporaryDirectory(prefix="bt-ros-cancel-") as log_dir:
        os.environ.update(
            ROS_LOG_DIR=log_dir, ROS_LOCALHOST_ONLY="1",
            ROS_DOMAIN_ID=str(211 + SCENARIOS.index(scenario)),
            RCUTILS_COLORIZED_OUTPUT="0",
        )
        navigation = None
        tree = None

        def wait_for(predicate, timeout, require_tree_alive=True):
            deadline = time.monotonic() + timeout
            while not predicate():
                require(navigation.process.poll() is None, "Mock navigation exited unexpectedly")
                if tree is not None and require_tree_alive:
                    require(tree.process.poll() is None, "Tree exited before confirmation")
                require(time.monotonic() < deadline, "Timed out waiting for cancellation behavior")
                time.sleep(0.02)

        try:
            delay = 1500 if scenario == "confirmed" else 4000 if scenario == "timeout" else 0
            args = [navigation_binary, "--ros-args",
                    "-p", "step_seconds:=" + ("0.2" if scenario == "late_success" else "1.0"),
                    "-p", "cancel_delay_ms:=" + str(delay),
                    "-p", "goal_response_delay_ms:=" + ("1200" if scenario == "late_accept" else "0"),
                    "-p", "accept_cancel:=" + ("false" if scenario in ("rejected", "late_success") else "true")]
            navigation = CapturedProcess(args)
            wait_for(lambda: "Mock navigation ready" in navigation.output(), 8)
            tree = CapturedProcess([binary])
            wait_for(lambda: "Move: goal sent (2, 3)" in tree.output(), 8)

            if scenario == "late_accept":
                require("Move: goal accepted" not in tree.output(), "Goal reply was not delayed")
            else:
                wait_for(lambda: "Move: distance remaining" in tree.output(), 5)
            require("Tree status: SUCCESS" not in tree.output(), "Task finished before test signal")

            started = time.monotonic()
            tree.process.send_signal(signal.SIGTERM if scenario == "sigterm" else signal.SIGINT)
            if scenario == "confirmed":
                wait_for(lambda: "Move: cancel accepted; waiting for final result" in tree.output(), 2)
                require("Move: final result after halt" not in tree.output(),
                        "Cancel acknowledgment must precede delayed final result")
                require(tree.process.poll() is None, "Exited on cancel acknowledgment alone")

            code = tree.process.wait(timeout=5)
            elapsed = time.monotonic() - started
            tree.reader.join(timeout=1)
            require(not tree.reader.is_alive(), "Tree output reader did not finish")
            text = tree.output()
            after_stop = text.split("Shutdown: requesting stop", 1)
            require(len(after_stop) == 2, "Shutdown sequence did not start")
            require("Tree status:" not in after_stop[1], "Tree kept ticking after shutdown request")
            require("Move: distance remaining" not in after_stop[1], "Halted task still reported feedback")
            require(text.count("Move: halted") == 1 and text.count("Move: cancel requested") == 1,
                    "Halt and cancellation must happen exactly once")
            require("Tree status: SUCCESS" not in text and "Move: result -> SUCCESS" not in text,
                    "Late result must not turn an interrupted tree into success")
            require(navigation.output().count("Goal: (2.0, 3.0)") == 1, "Unexpected goal count")

            if scenario in ("rejected", "timeout"):
                require(code == 2, "Unconfirmed task must exit with code 2")
                require(2.8 <= elapsed <= 4.5, "Expected bounded three-second shutdown wait")
                require("Shutdown: task end NOT confirmed" in text,
                        "Missing explicit unconfirmed outcome")
                require("Shutdown: no pending navigation task" not in text and
                        "Move: final result after halt" not in text,
                        "Must not claim the remote task has ended")
                if scenario == "rejected":
                    require("Move: cancel rejected; task end not confirmed" in text,
                            "Rejected cancellation was not reported")
                    require(navigation.output().count("Cancel request rejected") == 1,
                            "Server should reject exactly one cancel request")
                else:
                    require("Move: cancel accepted; waiting for final result" in text,
                            "Test did not exercise accepted-but-not-finished cancellation")
                    wait_for(lambda: "Navigation: CANCELED" in navigation.output(), 3,
                             require_tree_alive=False)
            else:
                expected = "SUCCEEDED" if scenario == "late_success" else "CANCELED"
                require(code == 0, "Confirmed task end must exit cleanly")
                final = "Move: final result after halt = " + expected
                require(final in text, "Missing final remote result")
                require("Shutdown: no pending navigation task" in text, "Missing confirmed shutdown")
                require(text.index(final) < text.index("Shutdown: no pending navigation task"),
                        "Shutdown must follow terminal result")
                wait_for(lambda: "Navigation: " + expected in navigation.output(), 2,
                         require_tree_alive=False)
                if scenario == "confirmed":
                    require(elapsed >= 1.4, "Did not wait for the delayed terminal result")
                if scenario == "late_accept":
                    require(text.index("Move: halted") < text.index("Move: goal accepted") <
                            text.index("Move: cancel requested"), "Late acceptance was not canceled")
                if scenario == "late_success":
                    require("Move: cancel rejected" in text, "Expected rejection before late success")
                    require("final result after halt = CANCELED" not in text,
                            "Task success must not be mislabeled as canceled")

            for line in text.splitlines():
                if "Shutdown:" in line or "cancel" in line or "final result after halt" in line:
                    print(line)
            print(f"PASS: {scenario}; exit={code}; shutdown_seconds={elapsed:.3f}")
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


if __name__ == "__main__":
    run(sys.argv[1], sys.argv[2], sys.argv[3])
