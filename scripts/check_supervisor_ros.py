#!/usr/bin/env python3
"""Synthetic ROS tests. No CARLA, real sensors, or /clock publisher are used."""

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import tempfile
import time
import traceback

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty
from pp_msgs.msg import (DrivingMode, EgoState, SensorHealth, SensorStatus,
                         SpeedRequest, TargetSpeed, ZoneInfo)
from pp_planning.supervisor_node import Supervisor


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


class Harness:
    def __init__(self, method='proposed'):
        rclpy.init(args=[])
        self.node = Supervisor(parameter_overrides=[Parameter('method', value=method),
                               Parameter('use_sim_time', value=True)])
        self.probe = rclpy.create_node('supervisor_ros_probe')
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.executor.add_node(self.probe)
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self.targets, self.modes = [], []
        self.target_sub = self.probe.create_subscription(
            TargetSpeed, '/control/target_speed', self.targets.append, qos)
        self.mode_sub = self.probe.create_subscription(
            DrivingMode, '/system/mode', self.modes.append, qos)
        self.ego_pub = self.probe.create_publisher(EgoState, '/ego/state', qos)
        self.req_pub = self.probe.create_publisher(SpeedRequest, '/planning/speed_requests', qos)
        self.health_pub = self.probe.create_publisher(SensorHealth, '/system/health', qos)
        self.zone_pub = self.probe.create_publisher(ZoneInfo, '/planning/zone_info', qos)
        self.estop_pub = self.probe.create_publisher(Bool, '/system/estop', qos)
        self.reset_pub = self.probe.create_publisher(Empty, '/system/reset', qos)
        pubs = [self.ego_pub, self.req_pub, self.health_pub, self.zone_pub,
                self.estop_pub, self.reset_pub, self.node.target_pub, self.node.mode_pub]
        self.spin(lambda: all(p.get_subscription_count() >= 1 for p in pubs), 4.0)
        require(self.probe.count_publishers('/control/target_speed') == 1,
                'Stop other supervisors/stubs in this ROS domain')
        require(self.probe.count_publishers('/clock') == 0,
                'This test requires an isolated domain without /clock')

    def spin(self, condition, timeout=2.5):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.01)
            if condition():
                return
        raise RuntimeError('Timed out waiting for ROS output')

    def flush(self, duration=0.04):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.005)

    def ego(self, tick, speed=0.0):
        msg = EgoState()
        msg.tick, msg.speed = tick, float(speed)
        msg.header.frame_id = 'map'
        msg.header.stamp.sec = 100 + tick // 8
        msg.header.stamp.nanosec = tick % 8 * 125_000_000
        msg.pose.orientation.w = 1.0
        return msg

    def inputs(self, tick, requests=None, fault=False, school=False, incomplete=False):
        if requests is None:
            requests = {'zone': (8.0, False), 'risk': (3.0, False)}
        for source, (speed, emergency) in requests.items():
            msg = SpeedRequest()
            msg.tick, msg.source = tick, source
            msg.speed, msg.emergency = float(speed), emergency
            self.req_pub.publish(msg)
        health = SensorHealth()
        health.tick, health.ego_state_ok = tick, True
        names = ('camera_front',) if incomplete else ('camera_front', 'lidar_top')
        for name in names:
            sensor = SensorStatus()
            sensor.name, sensor.ok = name, not (fault and name == 'camera_front')
            health.sensors.append(sensor)
        self.health_pub.publish(health)
        zone = ZoneInfo()
        zone.tick, zone.zone_type = tick, 1 if school else 0
        self.zone_pub.publish(zone)

    def wait_frame(self, tick):
        self.spin(lambda: any(m.tick == tick for m in self.targets)
                  and any(m.tick == tick for m in self.modes))
        return ([m for m in self.targets if m.tick == tick][-1],
                [m for m in self.modes if m.tick == tick][-1])

    def frame(self, tick, speed=0.0, **kwargs):
        self.inputs(tick, **kwargs)
        self.flush()
        self.ego_pub.publish(self.ego(tick, speed))
        return self.wait_frame(tick)

    def event(self, publisher, msg):
        publisher.publish(msg)
        self.flush()

    def reset_reason(self, expected):
        start = len(self.modes)
        self.reset_pub.publish(Empty())
        self.spin(lambda: any(expected in m.reason for m in self.modes[start:]))

    def result(self):
        return {'targets': [{'tick': m.tick, 'speed': m.speed, 'emergency': m.emergency,
                             'source': m.source} for m in self.targets],
                'modes': [{'tick': m.tick, 'mode': m.mode, 'reason': m.reason}
                          for m in self.modes]}

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()
        self.probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def normal(method):
    h = Harness(method)
    try:
        requests = {'zone': (8.0, False), 'risk': (3.0, False),
                    'aeb_baseline': (6.0, False)}
        target, mode = h.frame(1, requests=requests, school=True)
        expected = {'proposed': 3.0, 'aeb': 6.0, 'fixed_slow': 2.0}[method]
        require(target.speed == expected and not target.emergency, 'Wrong normal speed')
        require(mode.mode == DrivingMode.SCHOOL_ZONE, 'Wrong school-zone mode')
        require(target.header == h.ego(1).header, 'Output header was not copied from ego')
        if method == 'proposed':
            result = h.node.set_parameters([Parameter('reply_timeout', value=9.0)])
            require(not result[0].successful, 'Configuration silently changed at runtime')
            requests['zone'] = (8.0, True)
            target, mode = h.frame(2, requests=requests)
            require(target.speed == 3.0 and target.emergency, 'Emergency OR failed')
            require(mode.mode == DrivingMode.NORMAL, 'Normal AEB request latched MRM')
        return h.result()
    finally:
        h.close()


def deadline():
    h = Harness()
    try:
        h.inputs(1, requests={'zone': (8.0, False)})
        h.flush()
        ego = h.ego(1, 1.0)
        started = time.monotonic()
        while not h.targets and time.monotonic() - started < 2.5:
            h.ego_pub.publish(ego)  # Duplicates must not extend the deadline.
            h.flush(0.05)
        target, mode = h.wait_frame(1)
        elapsed = time.monotonic() - started
        require(target.speed == 0.0 and target.emergency, 'Missing input did not stop')
        require('risk' in mode.reason and elapsed >= 0.7, 'Wrong timeout classification')
        require(h.node.get_clock().now().nanoseconds == 0, 'ROS clock was not frozen')
        result = h.result()
        result['observed_wall_seconds'] = elapsed
        return result
    finally:
        h.close()


def fault_reset():
    h = Harness()
    try:
        for tick in range(1, 5):
            target, _ = h.frame(tick, fault=True, requests={'zone': (8.0, False)})
            require(target.speed == 0.0 and not target.emergency, 'F1 became hard braking')
        target, mode = h.frame(5)
        require(mode.mode == DrivingMode.MRC and target.speed == 0.0,
                'Recovery released stop or MRC was not reached')
        h.inputs(6, requests={'zone': (8.0, False)})
        h.flush()
        h.ego_pub.publish(h.ego(6))
        h.flush()
        h.reset_reason('RESET_REJECTED')
        h.inputs(6)
        target, mode = h.wait_frame(6)
        require(mode.mode == DrivingMode.MRC and target.speed == 0.0,
                'Rejected reset was queued and applied later')
        h.reset_reason('RESET_ACCEPTED')
        h.flush()
        require(h.targets[-1].speed == 0.0, 'Reset tick accelerated immediately')
        target, mode = h.frame(7)
        require(target.speed == 3.0 and mode.mode == DrivingMode.NORMAL, 'Reset did not release')
        return h.result()
    finally:
        h.close()


def estop():
    h = Harness()
    try:
        h.event(h.estop_pub, Bool(data=True))
        h.event(h.estop_pub, Bool(data=False))
        target, mode = h.frame(1, speed=1.0)
        require(target.emergency and target.speed == 0.0, 'Short estop pulse was lost')
        h.reset_reason('RESET_REJECTED')
        for tick in range(2, 7):
            target, mode = h.frame(tick)
        require(mode.mode == DrivingMode.MRC and target.emergency, 'Estop did not stay latched')
        h.event(h.estop_pub, Bool(data=True))
        h.reset_reason('ESTOP_ACTIVE')
        h.event(h.estop_pub, Bool(data=False))
        h.reset_reason('RESET_ACCEPTED')
        target, _ = h.frame(7)
        require(target.speed == 3.0 and not target.emergency, 'Estop reset failed')
        return h.result()
    finally:
        h.close()


def cache_and_health():
    h = Harness()
    try:
        h.inputs(2)
        h.flush()
        h.ego_pub.publish(h.ego(1))
        h.ego_pub.publish(h.ego(2))
        h.flush()
        require(not h.targets, 'Used future-tick inputs for an older ego')
        h.inputs(1)
        h.wait_frame(2)
        require([m.tick for m in h.targets] == [1, 2], 'Frame order was not preserved')
        require(all(m.speed == 3.0 for m in h.targets), 'Cached inputs were lost')
        target, mode = h.frame(3, incomplete=True)
        require(target.speed == 0.0 and target.emergency, 'Incomplete health was accepted')
        require('HEALTH_INVALID' in mode.reason, 'Wrong invalid-health reason')
        start = len(h.targets)
        h.ego_pub.publish(h.ego(1))
        h.spin(lambda: len(h.targets) > start)
        require(h.targets[-1].speed == 0.0 and h.targets[-1].emergency,
                'Session rewind reused an old normal decision')
        require(1 not in h.node.requests and 1 not in h.node.health,
                'Session rewind did not clear input caches')
        return h.result()
    finally:
        h.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--label', default='laptop')
    parser.add_argument('--output-root', type=Path, default=Path.home() / 'pp_notes' / 'day3')
    args = parser.parse_args()
    args.output_root.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='supervisor_ros_', dir=args.output_root))
    report = {'execution_label': args.label,
              'observed_at_utc': datetime.now(timezone.utc).isoformat(), 'cases': [],
              'scope': 'Synthetic ROS protocol checks, not real vehicle stopping performance'}
    tests = [('normal_proposed', lambda: normal('proposed')),
             ('normal_aeb', lambda: normal('aeb')),
             ('normal_fixed_slow', lambda: normal('fixed_slow')),
             ('steady_deadline', deadline), ('sensor_fault_reset', fault_reset),
             ('estop_reset', estop), ('cache_and_invalid_health', cache_and_health)]
    for name, function in tests:
        result = {'name': name, 'status': 'failed'}
        try:
            result['observations'] = function()
            result['status'] = 'passed'
            print(f'PASS {name}', flush=True)
        except Exception as error:
            result['error'] = str(error)
            result['traceback'] = traceback.format_exc()
            print(f'FAIL {name}: {error}', flush=True)
            if rclpy.ok():
                rclpy.shutdown()
        report['cases'].append(result)
    passed = len(report['cases']) == 7 and all(c['status'] == 'passed' for c in report['cases'])
    report['status'] = 'passed' if passed else 'failed'
    (out / 'summary.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    (out / 'summary.md').write_text('# Supervisor ROS check\n\n' + '\n'.join(
        f'- {c["name"]}: {c["status"]} {c.get("error", "")}'.rstrip()
        for c in report['cases']) + '\n')
    print(f'RESULT_DIR={out}', flush=True)
    print('SUPERVISOR_ROS_CHECK_PASS' if passed else 'SUPERVISOR_ROS_CHECK_FAIL', flush=True)
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
