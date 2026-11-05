#!/usr/bin/env python3
"""Five real ROS nodes with synthetic sensor/map/context fixtures; no vehicle dynamics."""

import argparse
import array
from copy import deepcopy
import json
import math
from pathlib import Path
import struct
import tempfile
import traceback

import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Empty
from nav_msgs.msg import Path as RoutePath
from pp_msgs.msg import SensorHealth, TargetSpeed, DrivingMode, SpeedRequest, RiskState, ZoneInfo, ZoneMap, ObstacleArray
from pp_safety.health_node import HealthMonitor
from pp_planning.supervisor_node import Supervisor
from pp_planning.zone_info_node import ZoneInfoManager
from pp_planning.risk_node import RiskEvaluator
from check_fusion_ros import Harness as FusionHarness, require
from check_zone_info_ros import route_map, obstacle_map
from check_zone_ros import make_map


class Harness(FusionHarness):
    def __init__(self, *, rule=False, route=True, occlusion=False, school=False):
        self.extra = []
        super().__init__()
        self.rule = rule
        self.health, self.targets, self.modes, self.requests, self.risks, self.infos = [], [], [], [], [], []
        root = Path(__file__).resolve().parents[1]
        try:
            sim = [Parameter('use_sim_time', value=True)]
            self.monitor = HealthMonitor(parameter_overrides=sim)
            self.extra.append(self.monitor)
            self.supervisor = Supervisor(parameter_overrides=sim)
            self.extra.append(self.supervisor)
            self.zone = ZoneInfoManager(cli_args=['--ros-args', '--params-file', str(root/'src/pp_bringup/config/zone_manager.yaml')])
            self.extra.append(self.zone)
            self.risk = RiskEvaluator(cli_args=['--ros-args', '--params-file', str(root/'src/pp_bringup/config/risk_evaluator.yaml')],
                rule_provider=lambda ego: self.rule,
                profile_provider=lambda ego: (self.zone.geometry['rear_buffer'],
                    self.zone.geometry['ego_half_width'], self.zone.get_parameter('occluder_source').value),
                road_provider=lambda obj, ego: (2.0, 0.0))
            self.extra.append(self.risk)
            for node in self.extra:
                self.executor.add_node(node)
            for kind, topic, destination in (
                    (SensorHealth, '/system/health', self.health),
                    (TargetSpeed, '/control/target_speed', self.targets),
                    (DrivingMode, '/system/mode', self.modes),
                    (SpeedRequest, '/planning/speed_requests', self.requests),
                    (RiskState, '/planning/risk', self.risks),
                    (ZoneInfo, '/planning/zone_info', self.infos)):
                self.probe.create_subscription(kind, topic, destination.append, 20)
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.map_pub = self.probe.create_publisher(ZoneMap, '/map/zones', latched)
            self.route_pub = self.probe.create_publisher(RoutePath, '/map/route', latched)
            self.obstacle_pub = self.probe.create_publisher(ObstacleArray, '/map/static_obstacles', latched)
            self.reset_pub = self.probe.create_publisher(Empty, '/system/reset', 20)
            self.spin(lambda: self.pubs['ego'].get_subscription_count() >= 5
                      and self.pubs['image'].get_subscription_count() >= 2
                      and self.pubs['points'].get_subscription_count() >= 2
                      and self.node.pub.get_subscription_count() >= 2
                      and self.monitor.pub.get_subscription_count() >= 3
                      and self.zone.pub.get_subscription_count() >= 2
                      and self.risk.request_pub.get_subscription_count() >= 2
                      and self.reset_pub.get_subscription_count() >= 1, 5.0)
            self.spin(lambda: all(self.probe.count_publishers(t) == n for t, n in (
                ('/perception/objects', 1), ('/planning/speed_requests', 2),
                ('/system/health', 1), ('/control/target_speed', 1))), 2.0)
            topics = self.probe.get_publisher_names_and_types_by_node(
                self.probe.get_name(), self.probe.get_namespace())
            require(not any(t in ('/perception/objects', '/planning/speed_requests',
                                 '/control/target_speed') for t, _ in topics), 'Probe bypassed real nodes')
            self.map_pub.publish(make_map(((1, 0.0, 80.0, 8.0),) if school else ()))
            path = route_map()
            for pose in path.poses:
                pose.pose.position.x += 100.0
                pose.pose.position.y = 20.0
            if route:
                self.route_pub.publish(path)
            obstacles = obstacle_map(empty=not occlusion)
            if occlusion:
                obstacles.obstacles[0].pose.position.x = 110.0
                obstacles.obstacles[0].pose.position.y = 17.0
            self.obstacle_pub.publish(obstacles)
            self.spin(lambda: self.zone.map_received and self.zone.obstacle_msg is not None
                      and (not route or (self.zone.route_msg is not None and self.risk.route is not None)))
        except Exception:
            self.close()
            raise

    def packet(self, tick, x=10.0, *, lateral=0.0, empty=False, support=True):
        packet = super().packet(tick, x, empty=empty, support=support)
        for box in packet['detections'].detections:
            box.x_min -= 100.0*lateral/x
            box.x_max -= 100.0*lateral/x
        cloud = packet['points']
        if packet['detections'].detections and cloud.width:
            points = ((x-0.1, lateral-0.1, 1.0), (x, lateral, 1.0), (x+0.1, lateral+0.1, 1.0))
            cloud.data = array.array('B', b''.join(struct.pack('<ffff', *p, 0.0) for p in points))
        return packet

    def send(self, tick, x=10.0, *, omit=(), lateral=0.0, **kwargs):
        packet = self.packet(tick, x, lateral=lateral, **kwargs)
        ego = packet['ego']
        ns = ego.header.stamp.sec*1_000_000_000+ego.header.stamp.nanosec
        self.pubs['clock'].publish(Clock(clock=deepcopy(ego.header.stamp)))
        self.spin(lambda: all(n.get_clock().now().nanoseconds == ns for n in [self.node]+self.extra))
        self.pubs['ego'].publish(ego)
        for name in ('image', 'info', 'points', 'detections'):
            if name not in omit:
                self.pubs[name].publish(packet[name])
        return packet

    def target(self, tick):
        self.spin(lambda: any(m.tick == tick for m in self.targets) and any(m.tick == tick for m in self.modes))
        return [m for m in self.targets if m.tick == tick][-1]

    def frame(self, tick, **kwargs):
        self.send(tick, **kwargs)
        return self.target(tick)

    def risk_state(self, tick):
        self.spin(lambda: any(m.tick == tick for m in self.risks))
        return [m for m in self.risks if m.tick == tick][-1]

    def reset(self):
        count = len(self.modes)
        self.reset_pub.publish(Empty())
        self.spin(lambda: any('RESET_' in m.reason for m in self.modes[count:]))
        return self.modes[-1].reason

    def cold_start_and_reset(self):
        target = self.frame(1)
        require(target.speed == 0.0 and target.emergency, 'Cold start did not fail closed')
        require(self.status(1) == 'VELOCITY_UNCONFIRMED', 'Cold start fabricated velocity')
        require(not any(m.tick == 1 for m in self.outputs), 'Cold start published unknown object')
        require(any(m.tick == 1 and 'INPUT_MISSING:risk' in m.reason for m in self.modes),
                'Cold start stopped for an unrelated reason')
        require(not any(m.tick == 1 and m.source == 'risk' for m in self.requests),
                'Cold start fabricated a risk request')
        for tick in range(2, 9):
            target = self.frame(tick)
            require(target.speed == 0.0 and self.supervisor.state.latched, 'Stop released automatically')
            require(self.risk_state(tick).decision == RiskState.PEDESTRIAN_YIELD, 'Person not yielded to')
            if tick == 2:
                require('RESET_REJECTED:NOT_STOPPED' in self.reset(), 'Early reset accepted')
        require(self.supervisor.state.mode == 'MRC', 'Stopped confirmation missing')
        require('RESET_ACCEPTED_WAIT_NEXT_TICK' in self.reset(), 'Fresh stopped reset failed')
        self.spin(lambda: any(t.tick == 8 and t.speed == 0.0 and not t.emergency for t in self.targets))
        target = self.frame(9)
        require(target.speed == 0.0 and not target.emergency, 'Reset bypassed pedestrian yield')

    def result(self):
        result = super().result()
        result.update(health=[dict(tick=m.tick, ego_ok=m.ego_state_ok,
            sensors=[dict(name=s.name, ok=s.ok, missing=s.ticks_since_last) for s in m.sensors]) for m in self.health],
            requests=[dict(tick=m.tick, source=m.source, speed=m.speed, emergency=m.emergency) for m in self.requests],
            risks=[dict(tick=m.tick, decision=m.decision, speed=m.v_allowed,
                        track_id=m.critical_track_id, reason=m.reason) for m in self.risks],
            targets=[dict(tick=m.tick, speed=m.speed, emergency=m.emergency) for m in self.targets],
            modes=[dict(tick=m.tick, mode=m.mode, reason=m.reason) for m in self.modes])
        return result

    def close(self):
        for node in getattr(self, 'extra', []):
            self.executor.remove_node(node)
            node.destroy_node()
        super().close()


def run_case(name):
    h = Harness(rule=None if name == 'unknown_rule' else False, route=name != 'missing_route',
                occlusion=name == 'map_occlusion_limit', school=name == 'school_zone_limit')
    try:
        if name in ('known_empty_chain', 'school_zone_limit', 'map_occlusion_limit'):
            target = h.frame(1, empty=True)
            expected = (8.0 if name == 'school_zone_limit' else
                        math.sqrt(88.0)-4.0 if name == 'map_occlusion_limit' else 12.0)
            require(abs(target.speed-expected) < 1e-6 and not target.emergency, 'Wrong composed speed')
            require(not h.output(1).objects, 'Expected successful empty perception')
            state = h.risk_state(1)
            require(target.header == state.header == h.output(1).header == h.packet(1)['ego'].header,
                    'Headers did not propagate from the same Ego frame')
            require(state.decision == (RiskState.OCCLUSION_STOPPABLE if name == 'map_occlusion_limit'
                                      else RiskState.FREE), 'Wrong risk classification')
            if name == 'school_zone_limit':
                h.spin(lambda: any(m.tick == 1 and m.mode == DrivingMode.SCHOOL_ZONE for m in h.modes))
        elif name == 'cold_start_reset_and_positive_clear':
            h.cold_start_and_reset()
            previous_id = h.output(9).objects[0].track_id
            for tick in range(10, 21):
                target = h.frame(tick, lateral=0.2*(tick-9))
                require(h.output(tick).objects[0].track_id == previous_id, 'Continuous ID changed')
                require(target.speed == (12.0 if tick == 20 else 0.0), 'Wrong positive-clear sequence')
            require(h.risk_state(20).decision == RiskState.FREE, 'Positive clearance not reflected')
        elif name == 'new_person_from_normal':
            require(h.frame(1, empty=True).speed == 12.0, 'Baseline not normal')
            target = h.frame(2)
            require(target.speed == 0.0 and target.emergency, 'New unconfirmed object reused old FREE')
            require(not any(m.tick == 2 and m.source == 'risk' for m in h.requests), 'Unknown risk published')
            require(h.frame(3).speed == 0.0 and h.supervisor.state.latched, 'Fresh track auto-released stop')
        elif name in ('camera_loss_and_reset', 'lidar_loss_and_reset'):
            require(h.frame(1, empty=True).speed == 12.0, 'Baseline not normal')
            missing = 'image' if name.startswith('camera') else 'points'
            for tick in range(2, 8):
                target = h.frame(tick, empty=True, omit=(missing,))
                require(target.speed == 0.0 and not target.emergency, 'Explicit sensor loss became hard brake')
                h.status(tick)
            require(h.supervisor.state.latched, 'Persistent sensor fault not latched')
            for tick in range(8, 15):
                require(h.frame(tick, empty=True).speed == 0.0, 'Receipt recovery auto-released stop')
            require('RESET_ACCEPTED_WAIT_NEXT_TICK' in h.reset(), 'Recovered stopped reset rejected')
            require(h.frame(15, empty=True).speed == 12.0, 'Reset did not restore normal request')
        elif name in ('missing_detector', 'empty_cloud_with_person'):
            h.frame(1, empty=True)
            kwargs = dict(omit=('detections',)) if name == 'missing_detector' else dict(support=False)
            target = h.frame(2, **kwargs)
            require(target.speed == 0.0 and target.emergency, 'Perception quality failure became normal')
            health = [m for m in h.health if m.tick == 2][-1]
            require(health.ego_state_ok and all(s.ok for s in health.sensors), 'Raw sensor receipt misclassified')
            reason = h.status(2)
            require(('WAIT_DETECTIONS' if name == 'missing_detector' else 'INSUFFICIENT_POINTS') in reason,
                    'Wrong Fusion failure diagnosis')
        elif name in ('unknown_rule', 'missing_route'):
            target = h.frame(1, empty=True)
            require(target.speed == 0.0 and target.emergency, 'Missing context became FREE')
            require(not h.risks and not any(m.source == 'risk' for m in h.requests), 'Unknown context published risk')
            require(not h.output(1).objects, 'Successful empty perception missing')
        elif name == 'lost_person_keeps_yield':
            h.cold_start_and_reset()
            previous_id = h.output(9).objects[0].track_id
            for tick in range(10, 14):
                target = h.frame(tick, empty=True)
                state = h.risk_state(tick)
                require(not h.output(tick).objects, 'Lost track fabricated a new observation')
                require(state.decision == RiskState.PEDESTRIAN_YIELD and state.critical_track_id == previous_id,
                        'Empty perception cleared a lost pedestrian')
                require(target.speed == 0.0 and not target.emergency, 'Yield hold changed classification')
        return h.result()
    finally:
        h.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root', type=Path, default=Path.home()/'pp_notes/day7')
    args = parser.parse_args()
    args.output_root.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='pipeline_ros_', dir=args.output_root))
    names = ('known_empty_chain', 'school_zone_limit', 'map_occlusion_limit',
        'cold_start_reset_and_positive_clear', 'new_person_from_normal',
        'camera_loss_and_reset', 'lidar_loss_and_reset', 'missing_detector',
        'empty_cloud_with_person', 'unknown_rule', 'missing_route', 'lost_person_keeps_yield')
    cases = []
    for name in names:
        case = dict(name=name, status='failed')
        try:
            case['observations'] = run_case(name)
            case['status'] = 'passed'
            print('PASS '+name, flush=True)
        except Exception as error:
            case['error'], case['traceback'] = str(error), traceback.format_exc()
            print(case['traceback'], flush=True)
            if rclpy.ok():
                rclpy.shutdown()
        cases.append(case)
    passed = all(c['status'] == 'passed' for c in cases)
    (out/'summary.json').write_text(json.dumps(dict(status='passed' if passed else 'failed',
        scope='Synthetic five-node ROS chain; no YOLO inference or vehicle dynamics', cases=cases),
        ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    print('RESULT_DIR='+str(out), flush=True)
    print('PIPELINE_ROS_CHECK_PASS' if passed else 'PIPELINE_ROS_CHECK_FAIL', flush=True)
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
