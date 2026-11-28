#!/usr/bin/python3
"""Lesson 20 fixture: simulated navigation, station and battery, no robot control."""

import time

import rclpy
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Float32
from std_srvs.srv import Trigger


class MockNavigation(Node):
    def __init__(self):
        super().__init__("mock_navigation")
        self.declare_parameter("accept_goal", True)
        self.declare_parameter("succeed", True)
        self.declare_parameter("step_seconds", 1.0)
        self.declare_parameter("battery_percent", 80.0)
        self.declare_parameter("action_name", "/mock_navigate_to_pose")
        self.declare_parameter("cancel_delay_ms", 0)
        self.declare_parameter("goal_response_delay_ms", 0)
        self.declare_parameter("accept_cancel", True)
        self.accept_goal = self.get_parameter("accept_goal").value
        self.succeed = self.get_parameter("succeed").value
        self.step_seconds = self.get_parameter("step_seconds").value
        if not 0.05 <= self.step_seconds <= 5.0:
            raise ValueError("step_seconds must be between 0.05 and 5.0")
        self.battery = self.get_parameter("battery_percent").value
        self.cancel_delay_ms = self.get_parameter("cancel_delay_ms").value
        self.goal_response_delay_ms = self.get_parameter("goal_response_delay_ms").value
        self.accept_cancel = self.get_parameter("accept_cancel").value
        if not 0 <= self.cancel_delay_ms <= 5000 or not 0 <= self.goal_response_delay_ms <= 5000:
            raise ValueError("simulated response delays must be between 0 and 5000 ms")
        self.publisher = self.create_publisher(Float32, "/battery_percent", 10)
        self.timer = self.create_timer(0.2, self.publish_battery)
        self.station = self.create_service(Trigger, "/check_station", self.check_station)
        self.action_group = ReentrantCallbackGroup()
        self.server = ActionServer(
            self, NavigateToPose, self.get_parameter("action_name").value, self.execute,
            goal_callback=self.accept, cancel_callback=self.cancel,
            callback_group=self.action_group,
        )
        self.get_logger().info("Mock navigation ready; battery and station also available")

    def publish_battery(self):
        self.publisher.publish(Float32(data=self.battery))

    def check_station(self, request, response):
        response.success = True
        response.message = "station ready"
        return response

    def accept(self, goal):
        time.sleep(self.goal_response_delay_ms / 1000.0)
        position = goal.pose.pose.position
        self.get_logger().info(f"Goal: ({position.x}, {position.y}), accept={self.accept_goal}")
        return GoalResponse.ACCEPT if self.accept_goal else GoalResponse.REJECT

    def cancel(self, goal_handle):
        if not self.accept_cancel:
            self.get_logger().info("Cancel request rejected")
            return CancelResponse.REJECT
        self.get_logger().info("Cancel request accepted")
        return CancelResponse.ACCEPT

    def finish_cancel(self, goal_handle, result):
        # Fault injection: acknowledging cancellation precedes actually finishing it.
        time.sleep(self.cancel_delay_ms / 1000.0)
        if rclpy.ok():
            goal_handle.canceled()
            self.get_logger().info("Navigation: CANCELED")
        return result

    def execute(self, goal_handle):
        result = NavigateToPose.Result()
        # Blocking work is confined to this mock server, on its own executor thread.
        # Battery publishing and cancellation remain runnable on the other threads.
        for remaining in range(9, -1, -1):
            deadline = time.monotonic() + self.step_seconds
            while rclpy.ok() and time.monotonic() < deadline:
                if goal_handle.is_cancel_requested:
                    return self.finish_cancel(goal_handle, result)
                time.sleep(0.02)
            if not rclpy.ok():
                return result
            if goal_handle.is_cancel_requested:
                return self.finish_cancel(goal_handle, result)
            feedback = NavigateToPose.Feedback()
            feedback.distance_remaining = float(remaining)
            goal_handle.publish_feedback(feedback)

        if self.succeed:
            goal_handle.succeed()
            self.get_logger().info("Navigation: SUCCEEDED")
        else:
            goal_handle.abort()
            self.get_logger().info("Navigation: ABORTED")
        return result


def main():
    rclpy.init()
    node = None
    executor = None
    try:
        node = MockNavigation()
        executor = MultiThreadedExecutor(num_threads=3)
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
