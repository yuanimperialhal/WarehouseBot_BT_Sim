#!/usr/bin/python3
"""Verify lesson 20's fixture independently of the learner's BT implementation."""

import threading
import unittest

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Float32
from std_srvs.srv import Trigger

from mock_navigation import MockNavigation


def completed(future):
    event = threading.Event()
    future.add_done_callback(lambda _: event.set())
    if not event.wait(8):
        raise AssertionError("ROS response timed out")
    return future.result()


class FixtureTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init(args=["--ros-args", "-p", "step_seconds:=0.05"])
        cls.server = MockNavigation()
        cls.observer = Node("mock_navigation_test")
        cls.client = ActionClient(cls.observer, NavigateToPose, "/mock_navigate_to_pose")
        cls.station = cls.observer.create_client(Trigger, "/check_station")
        cls.battery_event = threading.Event()
        cls.subscription = cls.observer.create_subscription(
            Float32, "/battery_percent", lambda msg: cls.battery_event.set(), 10)
        cls.executor = MultiThreadedExecutor(num_threads=4)
        cls.executor.add_node(cls.server)
        cls.executor.add_node(cls.observer)
        cls.thread = threading.Thread(target=cls.executor.spin)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.thread.join(timeout=5)
        cls.observer.destroy_node()
        cls.server.destroy_node()
        rclpy.shutdown()

    def setUp(self):
        self.server.accept_goal = True
        self.server.succeed = True
        self.server.step_seconds = 0.05
        self.server.cancel_delay_ms = 0
        self.server.goal_response_delay_ms = 0
        self.server.accept_cancel = True
        self.assertTrue(self.client.wait_for_server(timeout_sec=5))

    def send(self, callback=None):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x = 2.0
        goal.pose.pose.position.y = 3.0
        goal.pose.pose.orientation.w = 1.0
        return completed(self.client.send_goal_async(goal, feedback_callback=callback))

    def test_success_feedback_and_support_services(self):
        self.assertTrue(self.station.wait_for_service(timeout_sec=5))
        self.assertTrue(completed(self.station.call_async(Trigger.Request())).success)
        self.battery_event.clear()
        feedback = []
        handle = self.send(lambda msg: feedback.append(msg.feedback.distance_remaining))
        self.assertTrue(handle.accepted)
        result = completed(handle.get_result_async())
        self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertTrue(feedback)
        self.assertTrue(all(0 <= distance <= 9 for distance in feedback))
        self.assertTrue(self.battery_event.wait(2), "battery stopped during navigation")

    def test_rejected(self):
        self.server.accept_goal = False
        self.assertFalse(self.send().accepted)

    def test_aborted(self):
        self.server.succeed = False
        handle = self.send()
        self.assertTrue(handle.accepted)
        self.assertEqual(completed(handle.get_result_async()).status, GoalStatus.STATUS_ABORTED)

    def test_canceled(self):
        self.server.step_seconds = 0.2
        feedback = threading.Event()
        handle = self.send(lambda _: feedback.set())
        self.assertTrue(handle.accepted)
        self.assertTrue(feedback.wait(5))
        response = completed(handle.cancel_goal_async())
        self.assertTrue(response.goals_canceling)
        self.assertEqual(completed(handle.get_result_async()).status, GoalStatus.STATUS_CANCELED)

    def test_cancel_reply_precedes_terminal_result(self):
        self.server.step_seconds = 0.2
        self.server.cancel_delay_ms = 500
        feedback = threading.Event()
        handle = self.send(lambda _: feedback.set())
        self.assertTrue(feedback.wait(5))
        result = handle.get_result_async()
        response = completed(handle.cancel_goal_async())
        self.assertTrue(response.goals_canceling)
        self.assertFalse(result.done(), "Cancel acknowledgment was mistaken for completion")
        self.assertEqual(completed(result).status, GoalStatus.STATUS_CANCELED)

    def test_cancel_rejected_task_still_completes(self):
        self.server.accept_cancel = False
        feedback = threading.Event()
        handle = self.send(lambda _: feedback.set())
        self.assertTrue(feedback.wait(5))
        response = completed(handle.cancel_goal_async())
        self.assertFalse(response.goals_canceling)
        self.assertEqual(completed(handle.get_result_async()).status, GoalStatus.STATUS_SUCCEEDED)


if __name__ == "__main__":
    unittest.main()
