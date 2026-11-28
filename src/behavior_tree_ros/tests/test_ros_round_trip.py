"""Real C++ inspection tree with simulated navigation and fresh camera frames."""

import os
from pathlib import Path
import re
import signal
import sys
import tempfile
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from test_ros_service import CapturedProcess, require


SCENARIOS = ("success", "outbound_aborted", "cancel_outbound", "cancel_return")
GOALS = [(1.5, -0.55), (-2.0, -0.5)]


def goals_in(text, prefix):
    pattern = re.escape(prefix) + r"\(([-+\d.eE]+), ([-+\d.eE]+)\)"
    return [(float(x), float(y)) for x, y in re.findall(pattern, text)]


def run(binary, navigation_binary, scenario):
    require(scenario in SCENARIOS, "Unknown scenario: " + scenario)
    with tempfile.TemporaryDirectory(prefix="bt-ros-round-trip-") as log_dir:
        os.environ.update(
            ROS_LOG_DIR=log_dir, ROS_LOCALHOST_ONLY="1",
            ROS_DOMAIN_ID=str(221 + SCENARIOS.index(scenario)),
            RCUTILS_COLORIZED_OUTPUT="0",
        )
        tree = None
        navigation = None
        rclpy.init(args=[])
        camera_node = rclpy.create_node("round_trip_camera_" + scenario)
        camera = camera_node.create_publisher(
            Image, "/intel_realsense_r200_depth/image_raw", qos_profile_sensor_data)
        frame = Image(height=6, width=8, encoding="bgr8", is_bigendian=0,
                      step=24, data=bytes([32, 80, 160] * 48))
        next_frame = 0.0

        def photo_paths():
            return re.findall(r"Photo: saved (.+) -> SUCCESS", tree.output())

        def wait_for(predicate, timeout, tree_alive=True):
            nonlocal next_frame
            deadline = time.monotonic() + timeout
            while not predicate():
                require(navigation.process.poll() is None, "Navigation server exited unexpectedly")
                if tree is not None and tree_alive:
                    require(tree.process.poll() is None, "Tree exited before the expected result")
                require(time.monotonic() < deadline, "Timed out waiting for round-trip behavior")
                # Publish throughout navigation, including fresh frames after TakePhoto starts.
                now = time.monotonic()
                if now >= next_frame:
                    frame.header.stamp = camera_node.get_clock().now().to_msg()
                    camera.publish(frame)
                    next_frame = now + 0.1
                rclpy.spin_once(camera_node, timeout_sec=0.02)

        def verify_goals(count):
            text = tree.output()
            require(goals_in(text, "Move: goal sent ") == GOALS[:count],
                    "Tree must send the expected coordinates exactly once, in order")
            require(goals_in(navigation.output(), "Goal: ") == GOALS[:count],
                    "Server must receive the expected coordinates exactly once, in order")
            require(text.count("Station: request sent -> RUNNING") == 1,
                    "Station must be checked once for the whole trip")
            require(text.index("Station: station ready -> SUCCESS") < text.index("Move: goal sent"),
                    "Navigation started before station approval")
            if count == 2:
                sends = [match.start() for match in re.finditer("Move: goal sent", text)]
                require(sends[0] < text.index("Move: result -> SUCCESS") < sends[1],
                        "Return navigation started before outbound navigation succeeded")
                require("Tree status: SUCCESS" not in text[:sends[1]],
                        "The first goal must not complete the whole tree")
                require(text.count("Photo: waiting for a new image") == 1 and
                        len(photo_paths()) == 1,
                        "A successful outbound leg must produce exactly one inspection photo")
                require(text.index("Move: result -> SUCCESS") <
                        text.index("Photo: waiting for a new image") <
                        text.index("Photo: saved ") < sends[1],
                        "The photo must be captured after arrival and before return navigation")
                photo = Path(photo_paths()[0])
                require(photo.is_file(), "The reported inspection photo does not exist")
                data = photo.read_bytes()
                require(len(data) > 100 and data.startswith(b"\xff\xd8") and data.endswith(b"\xff\xd9"),
                        "The inspection photo must be a nonempty JPEG file")
            else:
                require("Photo:" not in text,
                        "Outbound failure or cancellation must prevent the inspection")

        try:
            navigation = CapturedProcess([
                navigation_binary, "--ros-args", "-p", "step_seconds:=0.3",
                "-p", "succeed:=" + ("false" if scenario == "outbound_aborted" else "true"),
                "-p", "cancel_delay_ms:=1500",
            ])
            wait_for(lambda: "Mock navigation ready" in navigation.output(), 8)
            tree = CapturedProcess([binary])
            wait_for(lambda: "Station: station ready -> SUCCESS" in tree.output(), 8)
            cancel = scenario.startswith("cancel_")
            count = 2 if scenario in ("success", "cancel_return") else 1

            if cancel:
                # Cancel only after this leg is accepted and has begun execution.
                wait_for(lambda: tree.output().count("Move: goal accepted") == count, 12)
                wait_for(lambda: "Move: distance remaining" in
                         tree.output().rsplit("Move: goal sent", 1)[-1], 5)
                require("Tree finished;" not in tree.output(), "Trip finished before the signal")
                started = time.monotonic()
                tree.process.send_signal(signal.SIGINT)
                wait_for(lambda: "Move: cancel accepted; waiting for final result" in tree.output(), 2)
                require("Move: final result after halt" not in tree.output(),
                        "Cancel acknowledgment must precede the delayed final result")
                require(tree.process.poll() is None, "Tree exited on cancellation acknowledgment")

                code = tree.process.wait(timeout=5)
                elapsed = time.monotonic() - started
                tree.reader.join(timeout=1)
                require(not tree.reader.is_alive(), "Tree output reader did not finish")
                text = tree.output()
                require(code == 0, "Confirmed cancellation must exit with code 0")
                require(elapsed >= 1.4, "Tree did not wait for the delayed terminal result")
                final = "Move: final result after halt = CANCELED"
                confirmed = "Shutdown: no pending navigation task"
                require(final in text and confirmed in text, "Missing final cancellation or confirmed shutdown")
                require(text.index("Move: cancel accepted;") < text.index(final) < text.index(confirmed),
                        "Shutdown must wait for final CANCELED, including on the outbound leg")
                require(text.count("Move: halted") == 1 and text.count("Move: cancel requested") == 1,
                        "Only the active navigation task must be halted and canceled")
                require("Shutdown: task end NOT confirmed" not in text, "Task termination was not confirmed")
                require("Tree finished;" not in text and "Tree status: SUCCESS" not in text,
                        "An interrupted trip must not be reported as completed")
                after_stop = text.split("Shutdown: requesting stop", 1)[-1]
                require("Tree status:" not in after_stop and "Move: distance remaining" not in after_stop,
                        "Ticking or navigation feedback continued after shutdown")
                require(text.count("Move: result -> SUCCESS") == count - 1,
                        "Only legs completed before cancellation may report success")
                wait_for(lambda: "Navigation: CANCELED" in navigation.output(), 2, tree_alive=False)
                require(navigation.output().count("Cancel request accepted") == 1,
                        "Server must receive exactly one cancellation")
                expected_events = ["Goal", "CANCELED"] if count == 1 else ["Goal", "SUCCEEDED", "Goal", "CANCELED"]
                detail = f"exit={code}; shutdown_seconds={elapsed:.3f}; final=CANCELED"
            else:
                wait_for(lambda: "Tree finished;" in tree.output(), 15)
                text = tree.output()
                expected = "SUCCESS" if scenario == "success" else "FAILURE"
                statuses = re.findall(r"Tree status: (RUNNING|SUCCESS|FAILURE)", text)
                require(statuses and statuses[-1] == expected and
                        all(status == "RUNNING" for status in statuses[:-1]),
                        "Tree must remain RUNNING until the expected terminal result")
                results = re.findall(r"Move: result -> (SUCCESS|FAILURE)", text)
                require(results == (["SUCCESS", "SUCCESS"] if scenario == "success" else ["FAILURE"]),
                        "Unexpected navigation results or missing failure propagation")
                require(text.rindex("Move: result -> " + expected) < text.index("Tree status: " + expected),
                        "Tree completion must follow the final navigation result")
                require(text.count("Move: goal accepted") == count, "Every sent goal must be accepted")
                ticks = text.count("Tree status:")
                end = time.monotonic() + 1.2
                wait_for(lambda: time.monotonic() >= end, 2)
                require(tree.output().count("Tree status:") == ticks, "Terminal tree restarted")
                tree.interrupt()
                require("Move: halted" not in tree.output(), "A completed Action must not be halted")
                require("Shutdown: no pending navigation task" in tree.output(), "Missing clean shutdown")
                expected_events = ["Goal", "SUCCEEDED", "Goal", "SUCCEEDED"] if scenario == "success" else ["Goal", "ABORTED"]
                detail = f"tree={expected}; exit=0"

            verify_goals(count)
            # Server events prove that each previous task terminates before the next is submitted.
            server_events = re.findall(r"Goal: \([^\n]+\)|Navigation: (?:SUCCEEDED|ABORTED|CANCELED)", navigation.output())
            events = ["Goal" if event.startswith("Goal:") else event.split(": ", 1)[1]
                      for event in server_events]
            require(events == expected_events, "Overlapping, repeated or unexpected navigation: " + repr(events))
            print(f"PASS: {scenario}; goals={GOALS[:count]}; events={events}; {detail}")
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
            camera_node.destroy_node()
            rclpy.shutdown()
            if tree is not None:
                # Only remove files named in this test's own process log.
                for saved in photo_paths():
                    photo = Path(saved)
                    if photo.parent == Path("/tmp/bt_inspection") and photo.name.startswith("photo_"):
                        photo.unlink(missing_ok=True)


if __name__ == "__main__":
    run(sys.argv[1], sys.argv[2], sys.argv[3])
