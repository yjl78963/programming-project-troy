#!/usr/bin/env python3
"""Synthetic HealthMonitor + Supervisor ROS checks; no CARLA required."""

import argparse
from copy import deepcopy
import json
import math
from pathlib import Path
import tempfile
import time
import traceback

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import Empty
from pp_msgs.msg import DrivingMode, EgoState, SensorHealth, SpeedRequest, TargetSpeed
from pp_safety.health_node import HealthMonitor
from pp_planning.supervisor_node import Supervisor


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


class Harness:
    def __init__(self):
        rclpy.init(args=[])
        sim = [Parameter('use_sim_time', value=True)]
        self.monitor, self.supervisor = HealthMonitor(parameter_overrides=sim), Supervisor(
            parameter_overrides=sim)
        self.probe = rclpy.create_node('health_ros_probe')
        self.executor = SingleThreadedExecutor()
        for node in (self.monitor, self.supervisor, self.probe):
            self.executor.add_node(node)
        reliable = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
        sensor_qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.health, self.targets, self.modes = [], [], []
        for msg_type, topic, output in (
            (SensorHealth, '/system/health', self.health),
            (TargetSpeed, '/control/target_speed', self.targets),
            (DrivingMode, '/system/mode', self.modes),
        ):
            self.probe.create_subscription(msg_type, topic, output.append, reliable)
        self.ego_pub = self.probe.create_publisher(EgoState, '/ego/state', reliable)
        self.req_pub = self.probe.create_publisher(SpeedRequest, '/planning/speed_requests', reliable)
        self.cam_pub = self.probe.create_publisher(Image, '/ego/camera/front/image_raw', sensor_qos)
        self.lidar_pub = self.probe.create_publisher(PointCloud2, '/ego/lidar/points', sensor_qos)
        self.clock_pub = self.probe.create_publisher(Clock, '/clock', reliable)
        self.reset_pub = self.probe.create_publisher(Empty, '/system/reset', reliable)
        self.spin(lambda: all(p.get_subscription_count() >= n for p, n in (
            (self.ego_pub, 2), (self.req_pub, 1), (self.cam_pub, 1), (self.lidar_pub, 1),
            (self.clock_pub, 2), (self.reset_pub, 1), (self.monitor.pub, 2),
            (self.supervisor.target_pub, 1), (self.supervisor.mode_pub, 1))), 5.0)
        for topic in ('/clock', '/system/health', '/control/target_speed', '/ego/state'):
            require(self.probe.count_publishers(topic) == 1,
                    f'Other publisher in test domain: {topic}; stop other nodes')

    def spin(self, predicate, timeout=3.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.005)
            if predicate():
                return
        raise RuntimeError('Timed out waiting for ROS output')

    def flush(self, seconds=0.02):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.002)

    @staticmethod
    def ego(tick):
        msg = EgoState()
        msg.tick, msg.speed = tick, 0.0
        msg.header.frame_id = 'map'
        ns = 100_000_000_000 + tick * 50_000_000
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 1_000_000_000)
        msg.pose.orientation.w = 1.0
        return msg

    def clock(self, ego, offset_ns=0):
        msg = Clock()
        ns = HealthMonitor.stamp_ns(ego) + offset_ns
        msg.clock.sec, msg.clock.nanosec = divmod(ns, 1_000_000_000)
        self.clock_pub.publish(msg)
        self.spin(lambda: self.monitor.get_clock().now().nanoseconds == ns)

    def sensors(self, ego, camera=True, lidar=True):
        if camera:
            msg = Image()
            msg.header = deepcopy(ego.header)
            msg.header.frame_id = 'camera_front_optical'
            msg.height, msg.width, msg.encoding, msg.step = 1, 1, 'bgr8', 3
            msg.data = bytes([0, 0, 0])
            self.cam_pub.publish(msg)
        if lidar:
            msg = PointCloud2()  # An empty cloud still proves message receipt.
            msg.header = deepcopy(ego.header)
            msg.header.frame_id = 'lidar_top'
            msg.height, msg.width, msg.is_dense = 1, 0, True
            self.lidar_pub.publish(msg)

    def frame(self, tick, camera=True, lidar=True, risk=3.0, late=False,
              clock=True, offset_ns=0):
        ego = self.ego(tick)
        if clock:
            self.clock(ego, offset_ns)
        for source, speed in (('zone', 8.0), ('risk', risk)):
            if speed is not None:
                msg = SpeedRequest()
                msg.header, msg.tick, msg.source, msg.speed = ego.header, tick, source, speed
                self.req_pub.publish(msg)
        if late:
            self.ego_pub.publish(ego)
            self.flush(0.015)
            self.sensors(ego, camera, lidar)
        else:
            self.sensors(ego, camera, lidar)
            self.ego_pub.publish(ego)
        self.spin(lambda: any(m.tick == tick for m in self.health)
                  and any(m.tick == tick for m in self.targets)
                  and any(m.tick == tick for m in self.modes))
        return (next(m for m in self.health if m.tick == tick),
                [m for m in self.targets if m.tick == tick][-1])

    def result(self):
        return {
            'health': [{'tick': m.tick, 'ego_ok': m.ego_state_ok,
                        'sensors': [{'name': s.name, 'ok': s.ok,
                                     'missing': s.ticks_since_last, 'delay_s': s.delay}
                                    for s in m.sensors]} for m in self.health],
            'targets': [{'tick': m.tick, 'speed': m.speed, 'emergency': m.emergency}
                        for m in self.targets],
            'modes': [{'tick': m.tick, 'mode': m.mode, 'reason': m.reason} for m in self.modes]}

    def close(self):
        self.executor.shutdown()
        for node in (self.monitor, self.supervisor, self.probe):
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def run_case(name):
    h = Harness()
    try:
        if name == 'normal_and_callback_order':
            for tick in (1, 2):
                health, target = h.frame(tick, late=tick == 2)
                require(health.ego_state_ok and all(s.ok for s in health.sensors), 'Not healthy')
                require(health.header == h.ego(tick).header, 'Ego header not copied')
                require(target.speed == 3.0 and not target.emergency, 'Normal speed failed')
            changed = h.monitor.set_parameters([Parameter('missing_limit', value=1)])
            require(not changed[0].successful, 'Configuration changed without restart')
        elif name in ('six_tick_camera_loss', 'six_tick_lidar_loss'):
            h.frame(1)
            camera_loss = name == 'six_tick_camera_loss'
            for tick in range(2, 8):
                health, target = h.frame(tick, camera=not camera_loss, lidar=camera_loss,
                                         risk=0.0 if tick < 7 else None)
                missing, other = (health.sensors if camera_loss else health.sensors[::-1])
                require(missing.ticks_since_last == tick - 1 and other.ok, 'Wrong loss counter')
                require(missing.ok == (tick < 7), 'Wrong six-tick boundary')
                require(target.speed == 0.0 and not target.emergency, 'F1 became hard braking')
            require(h.modes[-1].mode == DrivingMode.MRM, 'F1 did not enter MRM')
        elif name == 'never_received_and_empty_cloud':
            health, target = h.frame(1, camera=False, risk=None)
            require(not health.sensors[0].ok and health.sensors[1].ok,
                    'Absent camera or empty-cloud receipt was misclassified')
            require(all(math.isfinite(s.delay) for s in health.sensors), 'Invalid wire delay')
            require(target.speed == 0.0 and not target.emergency, 'Missing camera not reported')
        elif name == 'sensor_delay':
            health, target = h.frame(1, offset_ns=350_000_000, risk=None)
            require(all(not s.ok and s.delay >= 0.3 for s in health.sensors), 'Delay not detected')
            require(target.speed == 0.0 and not target.emergency, 'Delay classification failed')
        elif name == 'frozen_clock_and_duplicates':
            h.frame(1)
            h.sensors(h.ego(20))  # Future stamp must not refresh the current sample.
            started = time.monotonic()
            while time.monotonic() - started < 1.3:
                h.sensors(h.ego(1))
                h.ego_pub.publish(h.ego(1))
                h.flush(0.03)
            h.spin(lambda: not h.health[-1].ego_state_ok and h.targets[-1].emergency)
            require(all(not s.ok for s in h.health[-1].sensors), 'Duplicates hid sensor timeout')
            require(h.targets[-1].speed == 0.0, 'Frozen clock did not stop')
        elif name == 'recovery_requires_reset':
            h.frame(1)
            for tick in range(2, 8):
                h.frame(tick, camera=False, risk=0.0)
            for tick in range(8, 20):
                health, target = h.frame(tick)
                require(all(s.ok for s in health.sensors) and target.speed == 0.0,
                        'Recovery released the latched stop')
            require(h.modes[-1].mode == DrivingMode.MRC, 'Stop hold did not reach MRC')
            h.reset_pub.publish(Empty())
            h.spin(lambda: any('RESET_ACCEPTED' in m.reason for m in h.modes))
            _, target = h.frame(20)
            require(target.speed == 3.0 and not target.emergency, 'Reset did not release')
        elif name == 'session_rewind':
            h.frame(10)
            health, _ = h.frame(1, camera=False, risk=None)
            require(not health.sensors[0].ok, 'Previous session camera cache was reused')
        elif name == 'clock_not_ready':
            health, target = h.frame(1, clock=False)
            require(not health.ego_state_ok, 'Uninitialized sim clock accepted')
            require(target.speed == 0.0 and target.emergency, 'Unready clock did not stop')
        return h.result()
    finally:
        h.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root', type=Path, default=Path.home() / 'pp_notes/day3')
    args = parser.parse_args()
    args.output_root.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='health_ros_', dir=args.output_root))
    cases = []
    for name in ('normal_and_callback_order', 'six_tick_camera_loss', 'six_tick_lidar_loss',
                 'never_received_and_empty_cloud',
                 'sensor_delay', 'frozen_clock_and_duplicates', 'recovery_requires_reset',
                 'session_rewind', 'clock_not_ready'):
        case = {'name': name, 'status': 'failed'}
        try:
            case['observations'] = run_case(name)
            case['status'] = 'passed'
            print(f'PASS {name}', flush=True)
        except Exception as error:
            case['error'], case['traceback'] = str(error), traceback.format_exc()
            print(case['traceback'], flush=True)
            print(f'FAIL {name}: {error}', flush=True)
            if rclpy.ok():
                rclpy.shutdown()
        cases.append(case)
    passed = len(cases) == 9 and all(c['status'] == 'passed' for c in cases)
    report = {'scope': 'Synthetic ROS health/protocol checks; no real vehicle performance',
              'status': 'passed' if passed else 'failed', 'cases': cases}
    (out / 'summary.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    print(f'RESULT_DIR={out}', flush=True)
    print('HEALTH_ROS_CHECK_PASS' if passed else 'HEALTH_ROS_CHECK_FAIL', flush=True)
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
