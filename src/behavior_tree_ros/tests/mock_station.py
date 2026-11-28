#!/usr/bin/python3
"""Lesson 19 test fixture: station service plus periodic simulated battery.

The deliberately delayed service uses a separate callback group and executor
thread so simulated battery messages continue while a response is delayed.
"""

import time

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Float32
from std_srvs.srv import Trigger


class MockStation(Node):
    def __init__(self):
        super().__init__("mock_station")
        self.declare_parameter("ready", True)
        self.declare_parameter("delay_ms", 0)
        self.declare_parameter("battery_percent", 80.0)
        self.ready = self.get_parameter("ready").value
        self.delay_ms = self.get_parameter("delay_ms").value
        self.battery = self.get_parameter("battery_percent").value
        if not 0 <= self.delay_ms <= 10000:
            raise ValueError("delay_ms must be between 0 and 10000")

        self.publisher = self.create_publisher(Float32, "/battery_percent", 10)
        self.battery_timer = self.create_timer(0.2, self.publish_battery)
        self.service_group = MutuallyExclusiveCallbackGroup()
        self.service = self.create_service(
            Trigger, "/check_station", self.check_station,
            callback_group=self.service_group,
        )
        self.get_logger().info(
            f"Mock station ready: ready={self.ready}, delay_ms={self.delay_ms}; "
            f"publishing battery {self.battery}% at 5 Hz"
        )

    def publish_battery(self):
        # Read each tick so the classroom controls can inject low battery.
        self.publisher.publish(Float32(data=float(self.get_parameter("battery_percent").value)))

    def check_station(self, request, response):
        self.get_logger().info("Received /check_station request")
        # Fault injection only: slow external station, not a BT action implementation.
        time.sleep(self.delay_ms / 1000.0)
        response.success = self.ready
        response.message = "station ready" if self.ready else "station occupied"
        self.get_logger().info("Reply: " + response.message)
        return response


def main():
    rclpy.init()
    node = None
    executor = None
    try:
        node = MockStation()
        executor = MultiThreadedExecutor(num_threads=2)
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
