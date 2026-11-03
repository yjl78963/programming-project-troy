#!/usr/bin/env python3
"""Stub supervisor (docs/interfaces.md §6 "stub nodes").

Answers every /ego/state tick with a fixed /control/target_speed so the bridge can run in
lockstep before the real supervisor (pp_planning) exists. Replace with the real node later.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from pp_msgs.msg import EgoState, TargetSpeed

QOS_TICK = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE,
                      history=HistoryPolicy.KEEP_LAST)


class StubSupervisor(Node):
    def __init__(self):
        super().__init__('stub_supervisor')
        self.declare_parameter('speed', 30.0 / 3.6)  # m/s
        self.pub = self.create_publisher(TargetSpeed, '/control/target_speed', QOS_TICK)
        self.create_subscription(EgoState, '/ego/state', self.on_state, QOS_TICK)
        self.get_logger().info(f'stub supervisor: constant {self.get_parameter("speed").value:.2f} m/s')

    def on_state(self, s):
        m = TargetSpeed()
        m.header = s.header
        m.tick = s.tick
        m.speed = float(self.get_parameter('speed').value)
        m.emergency = False
        m.source = 'stub'
        self.pub.publish(m)


def main():
    rclpy.init()
    node = StubSupervisor()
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
