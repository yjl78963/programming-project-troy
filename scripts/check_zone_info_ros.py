#!/usr/bin/env python3
"""Synthetic map geometry/ZoneInfo integration, not real Risk or vehicle performance."""

import argparse
from copy import deepcopy
import json
import math
from pathlib import Path
import tempfile
import time
import traceback

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as RoutePath
from std_msgs.msg import Bool
from pp_msgs.msg import Obstacle, ObstacleArray, DrivingMode, ZoneInfo
from pp_planning import zone_info_node
from check_zone_ros import Harness as ZoneHarness, make_map, require


def route_map():
    msg = RoutePath()
    msg.header.frame_id, msg.header.stamp.sec = 'map', 100
    for x in (0.0, 100.0):
        pose = PoseStamped()
        pose.header = deepcopy(msg.header)
        pose.pose.position.x, pose.pose.orientation.w = x, 1.0
        msg.poses.append(pose)
    return msg


def obstacle_map(empty=False):
    msg = ObstacleArray()
    msg.header.frame_id, msg.header.stamp.sec = 'map', 100
    if not empty:
        box = Obstacle()
        box.id = 1
        box.pose.position.x, box.pose.position.y, box.pose.position.z = 50.0, -3.0, 1.0
        box.pose.orientation.w = 1.0
        box.size.x, box.size.y, box.size.z = 6.0, 2.0, 2.0
        msg.obstacles.append(box)
    return msg


class Harness(ZoneHarness):
    def __init__(self, route=True, obstacles=True):
        super().__init__(node_class=zone_info_node.ZoneInfoManager)
        self.infos = []
        qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.route_pub = self.probe.create_publisher(RoutePath, '/map/route', latched)
        self.obstacle_pub = self.probe.create_publisher(ObstacleArray, '/map/static_obstacles', latched)
        self.probe.create_subscription(ZoneInfo, '/planning/zone_info', self.infos.append, qos)
        self.spin(lambda: self.route_pub.get_subscription_count() >= 1
                  and self.obstacle_pub.get_subscription_count() >= 1
                  and self.zone.info_pub.get_subscription_count() >= 2)
        if route:
            self.route_pub.publish(route_map())
        if obstacles:
            self.obstacle_pub.publish(obstacle_map())
        self.flush()
        require(self.probe.count_publishers('/planning/zone_info') == 1, 'Other ZoneInfo publisher')

    def info(self, tick):
        self.spin(lambda: any(m.tick == tick for m in self.infos))
        return [m for m in self.infos if m.tick == tick][-1]

    def result(self):
        result = super().result()
        result['zone_info'] = [{'tick': m.tick, 'zone_type': m.zone_type,
            'speed_limit': m.speed_limit,
            'distance_to_next': m.dist_to_next_zone if math.isfinite(m.dist_to_next_zone) else None,
            'occlusions': [{'id': p.obstacle_id, 's_start': p.s_start, 's_end': p.s_end,
                           'gap': p.lateral_gap, 'cleared': p.cleared} for p in m.occlusions]}
                              for m in self.infos]
        return result


def run_case(name):
    h = Harness(route=name not in ('missing_route', 'late_geometry', 'expired_geometry'),
                obstacles=name not in ('missing_obstacles', 'late_geometry', 'expired_geometry'))
    try:
        if name == 'map_candidate':
            h.executor.remove_node(h.zone)
            h.zone.destroy_node()
            config = Path(__file__).resolve().parents[1] / 'src/pp_bringup/config/zone_manager.yaml'
            h.zone = zone_info_node.ZoneInfoManager(
                cli_args=['--ros-args', '--params-file', str(config)])
            h.executor.add_node(h.zone)
            h.spin(lambda: h.zone.map_received and h.zone.route_msg is not None
                   and h.zone.obstacle_msg is not None)
            target = h.frame(1)
            info = h.info(1)
            p, = info.occlusions
            require(info.header == h.ego(1).header, 'Wrong info header')
            require((p.s_start, p.s_end, p.lateral_gap, p.cleared) == (47, 53, 1, False), 'Wrong candidate')
            h.spin(lambda: h.modes[-1].mode == DrivingMode.SCHOOL_ZONE)
            require(target.speed == 8.0 and not target.emergency, 'Wrong speed')
        elif name == 'received_empty_obstacles':
            h.obstacle_pub.publish(obstacle_map(empty=True))
            h.flush()
            target = h.frame(1)
            require(not h.info(1).occlusions and target.speed == 8.0, 'Empty map mishandled')
        elif name in ('missing_route', 'missing_obstacles', 'expired_geometry'):
            target = h.frame(1)
            require(target.speed == 0.0 and target.emergency, 'Missing geometry did not stop')
            if name == 'expired_geometry':
                h.route_pub.publish(route_map())
                h.obstacle_pub.publish(obstacle_map())
                h.flush(0.08)
            require(not h.infos and not h.zone_requests, 'Published normal output without valid inputs')
        elif name == 'late_geometry':
            h.send(1)
            h.flush(0.08)
            require(not h.infos and not h.zone_requests, 'Premature output')
            h.route_pub.publish(route_map())
            h.obstacle_pub.publish(obstacle_map())
            require(h.target(1).speed == 8.0 and len(h.info(1).occlusions) == 1, 'Late inputs lost')
        elif name == 'rotated_and_tilted_boxes':
            for tick, axis, expected_start, expected_gap in ((1, 'z', 49, 1), (2, 'x', 47, 2)):
                msg = obstacle_map()
                box = msg.obstacles[0]
                box.pose.position.y, box.size.z = -5.0, 4.0
                setattr(box.pose.orientation, axis, math.sqrt(0.5))
                box.pose.orientation.w = math.sqrt(0.5)
                h.obstacle_pub.publish(msg)
                h.flush()
                h.frame(tick)
                p, = h.info(tick).occlusions
                require(abs(p.s_start - expected_start) < 1e-6
                        and abs(p.lateral_gap - expected_gap) < 1e-6, 'Wrong 3D footprint')
        elif name == 'invalid_geometry':
            bad_quat, bad_size, future, wrong = (obstacle_map() for _ in range(4))
            bad_quat.obstacles[0].pose.orientation.w = 0.0
            bad_size.obstacles[0].size.z = 0.0
            future.header.stamp.sec = 200
            wrong.header.frame_id = 'base_link'
            for tick, msg in enumerate((bad_quat, bad_size, future, wrong), 1):
                h.obstacle_pub.publish(msg)
                h.flush()
                h.send(tick)
                h.flush(0.06)
                require(not any(m.tick == tick for m in h.infos), 'Invalid geometry accepted')
                require(not any(m.tick == tick for m in h.zone_requests), 'Invalid speed request')
            for tick in range(5, 8):
                msg = route_map()
                if tick == 5:
                    msg.poses[0].header.frame_id = 'base_link'
                elif tick == 6:
                    msg.poses[0].pose.position.z = math.nan
                else:
                    msg.poses[1].pose.position.x = 0.0
                h.route_pub.publish(msg)
                h.obstacle_pub.publish(obstacle_map())
                h.flush()
                h.send(tick)
                h.flush(0.06)
                require(not any(m.tick == tick for m in h.infos), 'Invalid route accepted')
                require(not any(m.tick == tick for m in h.zone_requests), 'Invalid route speed request')
        elif name == 'blocked_corridor':
            msg = obstacle_map()
            msg.obstacles[0].pose.position.y = -1.0
            h.obstacle_pub.publish(msg)
            h.flush()
            target = h.frame(1)
            require(h.info(1).occlusions[0].lateral_gap == 0.0, 'Missing corridor overlap')
            require(target.speed == 0.0 and not target.emergency, 'Overlap did not request stop')
        elif name == 'no_next_zone':
            target = h.frame(1, 90.0)
            info = h.info(1)
            require(math.isinf(info.dist_to_next_zone) and info.next_speed_limit == 12.0,
                    'Wrong no-next-zone representation')
            require(not info.occlusions and target.speed == 12.0, 'Wrong route exit result')
        elif name == 'late_info_mode':
            real_pub, buffered = h.zone.info_pub, []
            h.zone.info_pub = type('DelayedPublisher', (), {'publish': lambda _, msg: buffered.append(msg)})()
            h.frame(1)
            real_pub.publish(buffered[0])
            h.spin(lambda: h.modes[-1].mode == DrivingMode.SCHOOL_ZONE)
            require(len([m for m in h.targets if m.tick == 1]) == 1, 'Late info reissued target')
            pub = h.probe.create_publisher(Bool, '/system/estop', 5)
            h.spin(lambda: pub.get_subscription_count() >= 1)
            pub.publish(Bool(data=True))
            h.spin(lambda: h.supervisor.state.latched)
            msg = deepcopy(buffered[0])
            msg.zone_type = 0
            real_pub.publish(msg)
            h.flush()
            require(h.supervisor.state.latched and h.modes[-1].mode == DrivingMode.MRM,
                    'Late info released emergency stop')
        elif name == 'session_restart':
            h.frame(10)
            h.send(1)
            h.flush(0.04)
            require(not any(m.tick == 1 for m in h.infos), 'Old session geometry reused')
            h.map_pub.publish(make_map())
            h.route_pub.publish(route_map())
            h.obstacle_pub.publish(obstacle_map())
            h.info(1)
            require(h.target(1).speed == 0.0, 'Session stop released automatically')
        elif name == 'slow_geometry_deadline':
            original = zone_info_node.evaluate_occlusions
            def slow(*args, **kwargs):
                time.sleep(0.82)
                return original(*args, **kwargs)
            zone_info_node.evaluate_occlusions = slow
            try:
                target = h.frame(1)
                require(not h.infos and not h.zone_requests and target.emergency,
                        'Slow computation published a normal reply after deadline')
            finally:
                zone_info_node.evaluate_occlusions = original
        return h.result()
    finally:
        h.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root', type=Path, default=Path.home() / 'pp_notes/day4')
    args = parser.parse_args()
    args.output_root.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='zone_info_', dir=args.output_root))
    cases = []
    names = ('map_candidate', 'received_empty_obstacles', 'missing_route', 'missing_obstacles',
             'late_geometry', 'expired_geometry', 'rotated_and_tilted_boxes', 'invalid_geometry',
             'blocked_corridor', 'no_next_zone', 'late_info_mode', 'session_restart', 'slow_geometry_deadline')
    for name in names:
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
    passed = len(cases) == len(names) and all(c['status'] == 'passed' for c in cases)
    report = {'scope': 'Synthetic map/ZoneInfo integration; Risk requests remain synthetic',
              'occluder_source': 'map', 'status': 'passed' if passed else 'failed', 'cases': cases}
    (out / 'summary.json').write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + '\n')
    print(f'RESULT_DIR={out}', flush=True)
    print('ZONE_INFO_ROS_CHECK_PASS' if passed else 'ZONE_INFO_ROS_CHECK_FAIL', flush=True)
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
