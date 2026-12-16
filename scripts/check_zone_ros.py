#!/usr/bin/env python3
"""Synthetic ZoneManager + HealthMonitor + Supervisor ROS integration."""

import argparse
from copy import deepcopy
import json
import math
from pathlib import Path
import tempfile
import time
import traceback

import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from pp_msgs.msg import SpeedRequest, Zone, ZoneMap
from pp_planning.zone_node import ZoneManager
from check_health_ros import Harness as HealthHarness, require


def make_map(zones=((1, 20.0, 80.0, 8.0),)):
    msg = ZoneMap()
    msg.header.frame_id, msg.header.stamp.sec = 'map', 100
    for kind, start, end, speed in zones:
        msg.zones.append(Zone(type=kind, s_start=float(start), s_end=float(end),
                              speed_limit=float(speed)))
    return msg


class Harness(HealthHarness):
    def __init__(self, initial=True, node_class=ZoneManager):
        super().__init__()
        self.zone_requests = []
        qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.probe.create_publisher(ZoneMap, '/map/zones', latched)
        if initial:
            self.map_pub.publish(make_map())  # Published BEFORE ZoneManager exists.
        config = Path(__file__).resolve().parents[1] / 'src/pp_bringup/config/zone_manager.yaml'
        self.zone = node_class(cli_args=['--ros-args', '--params-file', str(config)])
        self.executor.add_node(self.zone)
        self.probe.create_subscription(
            SpeedRequest, '/planning/speed_requests',
            lambda m: self.zone_requests.append(m) if m.source == 'zone' else None, qos)
        self.spin(lambda: self.ego_pub.get_subscription_count() >= 3
                  and self.map_pub.get_subscription_count() >= 1
                  and self.zone.pub.get_subscription_count() >= 2)
        if initial:
            self.spin(lambda: self.zone.map_received)
        require(self.probe.count_publishers('/planning/speed_requests') == 2,
                'Stop other speed-request publishers in this ROS domain')
        require(self.probe.count_publishers('/map/zones') == 1, 'Other map publisher exists')

    def send(self, tick, route_s=30.0, frame='map'):
        ego = self.ego(tick)
        ego.route_s, ego.header.frame_id = float(route_s), frame
        self.clock(ego)
        request = SpeedRequest()
        request.header, request.tick = deepcopy(ego.header), tick
        request.source, request.speed = 'risk', 20.0  # Only Risk remains synthetic.
        self.req_pub.publish(request)
        self.sensors(ego)
        self.ego_pub.publish(ego)
        return ego

    def target(self, tick):
        self.spin(lambda: any(m.tick == tick for m in self.targets)
                  and any(m.tick == tick for m in self.modes))
        return [m for m in self.targets if m.tick == tick][-1]

    def frame(self, tick, route_s=30.0):
        self.send(tick, route_s)
        return self.target(tick)

    def result(self):
        result = super().result()
        result['zone_requests'] = [
            {'tick': m.tick, 'speed': m.speed, 'emergency': m.emergency,
             'frame': m.header.frame_id, 'reason': m.reason} for m in self.zone_requests]
        return result

    def close(self):
        self.executor.remove_node(self.zone)
        self.zone.destroy_node()
        super().close()


def run_case(name):
    no_map = name in ('missing_map_deadline', 'late_map_within_deadline', 'late_map_after_deadline')
    h = Harness(initial=not no_map)
    try:
        if name == 'latched_map_and_normal':
            target = h.frame(1)
            h.spin(lambda: len(h.zone_requests) == 1)
            request = h.zone_requests[0]
            require(request.header == h.ego(1).header and request.tick == 1, 'Wrong output header')
            require(target.speed == 8.0 and not target.emergency, 'Wrong zone speed')
            h.ego_pub.publish(h.ego(1))
            h.map_pub.publish(make_map())
            h.flush(0.06)
            require(len(h.zone_requests) == 1, 'Duplicate request for the same tick')
            changed = h.zone.set_parameters([Parameter('decel', value=3.0)])
            require(not changed[0].successful, 'Configuration changed without restart')
        elif name == 'approach_and_boundaries':
            h.map_pub.publish(make_map(((1, 20.0, 80.0, 4.0),)))
            h.flush()
            for tick, s, expected in ((1, 0, math.sqrt(88)), (2, 18, 4), (3, 20, 4), (4, 80, 12)):
                target = h.frame(tick, s)
                require(abs(target.speed - expected) < 1e-6, 'Wrong approach/boundary speed')
                require(not target.emergency, 'Normal zone request became emergency')
        elif name == 'received_empty_map':
            h.map_pub.publish(make_map(()))
            h.flush()
            target = h.frame(1)
            require(target.speed == 12.0 and not target.emergency, 'Empty map was not accepted')
        elif name == 'missing_map_deadline':
            started = time.monotonic()
            target = h.frame(1)
            require(target.speed == 0.0 and target.emergency, 'Missing map did not stop')
            require(not h.zone_requests and 'zone' in h.modes[-1].reason, 'Wrong missing input')
            require(time.monotonic() - started >= 0.7, 'Deadline fired too early')
        elif name == 'late_map_within_deadline':
            h.send(1)
            h.flush(0.08)
            require(not h.zone_requests, 'Requested a speed without map')
            h.map_pub.publish(make_map())
            target = h.target(1)
            require(target.speed == 8.0 and not target.emergency, 'Late map was not used')
        elif name == 'late_map_after_deadline':
            ego = h.send(1)
            started = time.monotonic()
            while time.monotonic() - started < 0.9:
                h.ego_pub.publish(ego)
                h.flush(0.03)
            target = h.target(1)
            require(target.speed == 0.0 and target.emergency, 'Duplicates delayed stop')
            h.map_pub.publish(make_map())
            h.flush(0.04)
            require(not h.zone_requests, 'Published an expired normal request')
        elif name == 'invalid_maps_and_frames':
            bad = make_map(((1, 20.0, 80.0, -1.0),))
            wrong_frame = make_map()
            wrong_frame.header.frame_id = 'base_link'
            future = make_map()
            future.header.stamp.sec = 200
            for tick, zone_map in enumerate((bad, wrong_frame, future, make_map()), 1):
                h.map_pub.publish(zone_map)
                h.flush()
                h.send(tick, frame='base_link' if tick == 4 else 'map')
                h.flush(0.08)
                require(not any(m.tick == tick for m in h.zone_requests),
                        'Accepted invalid map/ego frame or future map')
        elif name == 'invalid_position':
            target = h.frame(1, math.nan)
            require(not h.zone_requests and target.speed == 0.0 and target.emergency,
                    'Invalid route_s did not stop')
        elif name == 'session_restart':
            h.frame(10)
            h.send(1)
            h.flush(0.04)
            require(not any(m.tick == 1 for m in h.zone_requests), 'Old session map reused')
            h.map_pub.publish(make_map())
            h.spin(lambda: any(m.tick == 1 for m in h.zone_requests))
            target = h.target(1)
            require(target.speed == 0.0 and target.emergency, 'Session restart released stop')
        return h.result()
    finally:
        h.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root', type=Path, default=Path.home() / 'pp_notes/day4')
    args = parser.parse_args()
    args.output_root.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='zone_ros_', dir=args.output_root))
    cases = []
    for name in ('latched_map_and_normal', 'approach_and_boundaries', 'received_empty_map',
                 'missing_map_deadline', 'late_map_within_deadline', 'late_map_after_deadline',
                 'invalid_maps_and_frames', 'invalid_position', 'session_restart'):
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
    report = {'scope': 'Synthetic speed-request ROS integration; no occlusion/vehicle validation',
              'status': 'passed' if passed else 'failed', 'cases': cases}
    (out / 'summary.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    print(f'RESULT_DIR={out}', flush=True)
    print('ZONE_ROS_CHECK_PASS' if passed else 'ZONE_ROS_CHECK_FAIL', flush=True)
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
