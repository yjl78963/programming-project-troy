"""Sensor receipt monitoring; run with a single-threaded executor."""

from collections import OrderedDict
from dataclasses import replace
import math
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import Image, PointCloud2
from pp_msgs.msg import EgoState, SensorHealth, SensorStatus

from .health_core import Sample, evaluate_health


class HealthMonitor(Node):
    names = ('camera_front', 'lidar_top')

    def __init__(self, **kwargs):
        super().__init__('health_monitor', **kwargs)
        defaults = dict(missing_limit=6, delay_limit=0.3, sensor_timeout=1.0,
                        ego_timeout=1.0, join_wait=0.05)
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.policy = {name: self.get_parameter(name).value for name in defaults}
        self.join_wait = self.policy.pop('join_wait')
        if not math.isfinite(self.join_wait) or not 0 < self.join_wait < 0.8:
            raise ValueError('join_wait must be between 0 and 0.8 seconds')
        evaluate_health(tick=0, samples={}, ego_received_at=None, now=0.0,
                        required_sensors=self.names, **self.policy)
        self.pending, self.tick_by_stamp = OrderedDict(), OrderedDict()
        self.raw = {name: OrderedDict() for name in self.names}
        self.samples = {}
        self.last_seen = self.last_ego = self.last_received = None
        self.last_ros = self.signature = None
        reliable = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
        sensor_qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(SensorHealth, '/system/health', reliable)
        self.create_subscription(EgoState, '/ego/state', self.on_ego, reliable)
        for name, msg_type, topic in (
            ('camera_front', Image, '/ego/camera/front/image_raw'),
            ('lidar_top', PointCloud2, '/ego/lidar/points'),
        ):
            self.create_subscription(msg_type, topic,
                                     lambda msg, name=name: self.on_sensor(name, msg), sensor_qos)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.01, self.drain, clock=self.steady)
        self.add_on_set_parameters_callback(lambda params: SetParametersResult(
            successful=not any(p.name in defaults or p.name == 'use_sim_time' for p in params),
            reason='Restart health_monitor to change configuration'))
        self.get_logger().info('waiting for ego, camera and lidar; time limits are provisional')

    @staticmethod
    def stamp_ns(msg):
        return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec

    @staticmethod
    def trim(cache):
        while len(cache) > 64:
            del cache[next(iter(cache))]

    def reset_cache(self):
        self.pending.clear()
        self.tick_by_stamp.clear()
        self.samples.clear()
        for cache in self.raw.values():
            cache.clear()
        self.last_seen = self.last_ego = self.last_received = None
        self.signature = None
        self.get_logger().warning('SESSION_CHANGED: receipt caches cleared')

    def observe_clock(self):
        now = self.get_clock().now().nanoseconds
        if self.last_ros is not None and now < self.last_ros:
            self.reset_cache()
        self.last_ros = now
        return now

    def on_sensor(self, name, msg):
        ros_now = self.observe_clock()
        stamp = self.stamp_ns(msg)
        if stamp <= 0 or stamp in self.raw[name]:
            return  # A duplicate must not refresh its first monotonic receipt time.
        self.raw[name][stamp] = (time.monotonic(), ros_now)
        self.trim(self.raw[name])

    def on_ego(self, msg):
        self.observe_clock()
        key = (msg.tick, self.stamp_ns(msg))
        if key == self.last_seen:
            return
        if self.last_seen is not None and (
                key[0] <= self.last_seen[0] or key[1] <= self.last_seen[1]):
            self.reset_cache()
        self.last_seen = key
        self.tick_by_stamp[key[1]] = msg.tick
        self.trim(self.tick_by_stamp)
        self.pending[msg.tick] = (msg, time.monotonic())
        if len(self.pending) > 64:
            # An overloaded monitor must report an invalid ego, not drop silently.
            old, received = self.pending.popitem(last=False)[1]
            self.publish(old, self.report(old, None, time.monotonic()))

    def clock_ready(self, ego):
        return 0 < self.stamp_ns(ego) <= self.get_clock().now().nanoseconds

    def collect(self, tick):
        ros_now = self.get_clock().now().nanoseconds
        for name in self.names:
            for stamp, (received, receipt_ros) in self.raw[name].items():
                sensor_tick = self.tick_by_stamp.get(stamp)
                previous = self.samples.get(name)
                if (sensor_tick is None or sensor_tick > tick
                        or (previous is not None and sensor_tick <= previous.tick)):
                    continue
                # If /clock callback lagged behind the sensor callback, use the
                # first later available ROS time as a conservative upper bound.
                receipt_ros = receipt_ros if receipt_ros >= stamp else ros_now
                delay = (receipt_ros - stamp) / 1e9 if receipt_ros >= stamp else math.nan
                self.samples[name] = Sample(sensor_tick, received, delay)

    def report(self, ego, received, now):
        ready = self.clock_ready(ego)
        report = evaluate_health(
            tick=ego.tick, samples=self.samples,
            ego_received_at=received if ready else None,
            now=now, required_sensors=self.names, **self.policy)
        return report if ready else replace(report, ego_reason='CLOCK_NOT_READY')

    def publish(self, ego, report):
        msg = SensorHealth()
        msg.header, msg.tick = ego.header, ego.tick
        msg.ego_state_ok = report.ego_state_ok
        for check in report.sensors:
            status = SensorStatus()
            status.name, status.ok = check.name, check.ok
            status.ticks_since_last = check.ticks_since_last
            status.delay = check.delay if math.isfinite(check.delay) else 0.0
            msg.sensors.append(status)
        signature = (report.ego_state_ok, tuple((s.ok, s.reason) for s in report.sensors))
        if signature != self.signature and not report.all_ok:
            detail = ', '.join(f'{s.name}:{s.reason}' for s in report.sensors)
            self.get_logger().warning(f'tick={ego.tick}; ego={report.ego_reason}; {detail}')
        self.signature = signature
        self.pub.publish(msg)

    def drain(self):
        self.observe_clock()
        now = time.monotonic()
        while self.pending:
            tick = next(iter(self.pending))
            ego, received = self.pending[tick]
            stamp = self.stamp_ns(ego)
            complete = self.clock_ready(ego) and all(stamp in self.raw[n] for n in self.names)
            if not complete and now - received < self.join_wait:
                return
            self.collect(tick)
            self.publish(ego, self.report(ego, received, now))
            self.last_ego, self.last_received = ego, received
            del self.pending[tick]
        if self.last_ego is not None:
            report = self.report(self.last_ego, self.last_received, now)
            signature = (report.ego_state_ok, tuple((s.ok, s.reason) for s in report.sensors))
            if not report.all_ok and signature != self.signature:
                self.publish(self.last_ego, report)  # Watchdog event for the last known tick.


def main(args=None):
    rclpy.init(args=args)
    node = HealthMonitor()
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
