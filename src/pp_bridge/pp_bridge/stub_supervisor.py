#!/usr/bin/env python3
"""Stub supervisor (docs/interfaces.md §6 "stub nodes").

Answers every /ego/state tick with a /control/target_speed so the bridge can run in lockstep
before the real supervisor (pp_planning) exists. Replace with the real node later.

  speed:   constant target (m/s), used when `profile` is empty
  profile: step schedule for controller tests, "t:v,t:v,..." (s since the first tick : m/s),
           an "e" after v = emergency, e.g. "0:8.33,10:0,14:5.56,22:8.33e"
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
        self.declare_parameter('profile', '')
        self.steps = []
        prof = str(self.get_parameter('profile').value).replace(' ', '')
        for item in ([] if prof.lower() in ('', 'none') else prof.split(',')):
            if item:
                t, v = item.split(':')
                self.steps.append((float(t), float(v.rstrip('e')), v.endswith('e')))
        self.steps.sort()
        self.t0 = None
        self.pub = self.create_publisher(TargetSpeed, '/control/target_speed', QOS_TICK)
        self.create_subscription(EgoState, '/ego/state', self.on_state, QOS_TICK)
        if self.steps:
            self.get_logger().info(f'stub supervisor: profile {self.steps} (s, m/s, emergency)')
        else:
            self.get_logger().info(f'stub supervisor: constant {self.get_parameter("speed").value:.2f} m/s')

    def on_state(self, s):
        m = TargetSpeed()
        m.header = s.header
        m.tick = s.tick
        t = s.header.stamp.sec + 1e-9 * s.header.stamp.nanosec
        if self.t0 is None:
            self.t0 = t
        m.speed, m.emergency = float(self.get_parameter('speed').value), False
        for ts, v, em in self.steps:
            if t - self.t0 >= ts - 1e-6:
                m.speed, m.emergency = v, em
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
