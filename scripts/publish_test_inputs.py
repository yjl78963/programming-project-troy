#!/usr/bin/env python3
"""Publish synthetic ROS inputs without CARLA, camera, LiDAR, or YOLO.

nominal: moving ego + empty detections; person: moving ego + one test box.
Timestamps use this node's default system clock, not a simulated /clock.
"""

import argparse
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from pp_msgs.msg import Detection2D, Detection2DArray, EgoState


class TestInputPublisher(Node):
    def __init__(self, case, rate, ticks):
        super().__init__('synthetic_input_publisher')
        self.case = case
        self.rate = rate
        self.total_ticks = ticks
        self.tick = 0
        self.finished = False
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.ego_pub = self.create_publisher(EgoState, '/ego/state', qos)
        self.det_pub = self.create_publisher(
            Detection2DArray, '/perception/detections', qos)
        self.timer = self.create_timer(1.0 / rate, self.publish_tick)
        self.get_logger().info(
            f'[synthetic] case={case}, rate={rate:g}Hz, ticks={ticks}; '
            'system-clock timestamps, no CARLA/YOLO')

    def publish_tick(self):
        self.tick += 1
        stamp = self.get_clock().now().to_msg()
        ego = EgoState()
        ego.header.stamp = stamp
        ego.header.frame_id = 'map'
        ego.tick = self.tick
        ego.speed = 5.0
        ego.route_s = (self.tick - 1) * ego.speed / self.rate
        ego.pose.position.x = ego.route_s
        ego.pose.orientation.w = 1.0
        ego.lane_index = 0
        ego.lane_count = 1

        detections = Detection2DArray()
        detections.header.stamp = stamp
        detections.header.frame_id = 'camera_front_optical'
        detections.tick = self.tick
        if self.case == 'person':
            box = Detection2D()
            box.class_name = 'person'
            box.score = 0.9
            box.x_min, box.y_min = 580.0, 240.0
            box.x_max, box.y_max = 700.0, 680.0
            detections.detections.append(box)

        self.ego_pub.publish(ego)
        self.det_pub.publish(detections)
        self.get_logger().info(
            f'[synthetic] tick={self.tick}, '
            f'stamp={stamp.sec}.{stamp.nanosec:09d}, '
            f'x={ego.route_s:.2f}m, detections={len(detections.detections)}')
        if self.tick >= self.total_ticks:
            self.timer.cancel()
            self.finished = True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case', choices=('nominal', 'person'), default='nominal')
    parser.add_argument('--rate', type=float, default=2.0, help='Publish frequency, Hz')
    parser.add_argument('--ticks', type=int, default=120, help='Number of tick pairs')
    args = parser.parse_args()
    if not math.isfinite(args.rate) or args.rate <= 0 or args.ticks <= 0:
        parser.error('--rate must be finite and positive; --ticks must be positive')

    rclpy.init(args=[])
    node = TestInputPublisher(args.case, args.rate, args.ticks)
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.2)
        if node.finished:
            node.get_logger().info(f'[synthetic] completed {node.tick} ticks')
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
