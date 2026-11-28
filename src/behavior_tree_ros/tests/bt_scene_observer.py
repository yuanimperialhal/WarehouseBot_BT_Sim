#!/usr/bin/env python3
"""RViz teaching markers from /rosout. Sends no navigation, velocity or battery data."""
import rclpy
import math
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rcl_interfaces.msg import Log
from visualization_msgs.msg import Marker, MarkerArray
from scene_state import SceneState, reduce_log


COLORS = {
    'IDLE': (0.40, 0.44, 0.49), 'RUNNING': (1.0, 0.78, 0.08),
    'SUCCESS': (0.14, 0.83, 0.35), 'FAILURE': (0.94, 0.15, 0.15),
    'HALTED': (1.0, 0.43, 0.06),
}


class SceneObserver(Node):
    def __init__(self):
        super().__init__('bt_scene_observer')
        for name, value in [('start_x', -2.0), ('start_y', -0.5),
                            ('board_x', 0.0), ('board_y', -3.6)]:
            self.declare_parameter(name, value)
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('runner_logger', 'behavior_tree_runner')
        self.declare_parameter('station_names', ['START', 'WAREHOUSE'])
        self.declare_parameter('station_x', [self.value('start_x'), 1.5])
        self.declare_parameter('station_y', [self.value('start_y'), -0.55])
        names, xs, ys = (self.value(key) for key in ('station_names', 'station_x', 'station_y'))
        if not names or len(names) != len(xs) or len(names) != len(ys):
            raise ValueError('Station marker names and coordinates must have equal nonzero lengths')
        if any(not math.isfinite(value) for value in [*xs, *ys]):
            raise ValueError('Station marker coordinates must be finite')
        self.state = SceneState()
        output_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(MarkerArray, '/bt_scene/markers', output_qos)
        # Volatile input avoids replaying a previous run's historic rosout messages.
        input_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.VOLATILE)
        self.subscription = self.create_subscription(Log, '/rosout', self.on_log, input_qos)
        self.timer = self.create_timer(0.5, self.publish_markers)

    def value(self, name):
        return self.get_parameter(name).value

    def on_log(self, message):
        if message.name != self.value('runner_logger'):
            return
        self.state = reduce_log(self.state, message.msg)

    def marker(self, identifier, kind, x, y, z, color):
        marker = Marker()
        marker.header.frame_id = self.value('frame_id')
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'bt_scene'
        marker.id = identifier
        marker.type = kind
        marker.action = Marker.ADD
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = x, y, z
        marker.pose.orientation.w = 1.0
        marker.color.r, marker.color.g, marker.color.b = color
        marker.color.a = 1.0
        return marker

    def label(self, identifier, x, y, z, text, color=(1.0, 1.0, 1.0), size=0.16):
        marker = self.marker(identifier, Marker.TEXT_VIEW_FACING, x, y, z, color)
        marker.scale.z = size
        marker.text = text
        return marker

    def publish_markers(self):
        x, y = self.value('board_x'), self.value('board_y')
        markers = [self.label(0, x, y + 0.6, 0.25, 'BEHAVIOR TREE - LOG VIEW', size=0.2)]
        rows = [('CheckBattery', self.state.battery), ('CheckStation', self.state.station),
                ('MoveRobot', self.state.move), ('Tree', self.state.tree)]
        for index, (name, status) in enumerate(rows):
            row_y = y - index * 0.55
            tile = self.marker(10 + index, Marker.CUBE, x, row_y, 0.03, COLORS[status])
            tile.scale.x, tile.scale.y, tile.scale.z = 2.5, 0.45, 0.06
            markers += [tile, self.label(20 + index, x, row_y, 0.15, name + ': ' + status,
                                         color=(0.05, 0.05, 0.08), size=0.18)]
        markers.append(self.label(30, x, y - 2.15, 0.2, self.state.detail, size=0.14))
        markers.append(self.label(31, x, y - 2.5, 0.2, 'Log-derived teaching hints; not full BT introspection', size=0.11))
        for index, (name, px, py) in enumerate(zip(
                self.value('station_names'), self.value('station_x'), self.value('station_y'))):
            color = (0.2, 0.7, 1.0) if index == 0 else (0.7, 0.3, 1.0)
            target = self.marker(1000 + 2 * index, Marker.CYLINDER, px, py, 0.02, color)
            target.scale.x, target.scale.y, target.scale.z = 0.4, 0.4, 0.04
            markers += [target, self.label(1001 + 2 * index, px, py + 0.35, 0.35, name, color, 0.22)]
        self.publisher.publish(MarkerArray(markers=markers))


def main():
    rclpy.init()
    node = SceneObserver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
