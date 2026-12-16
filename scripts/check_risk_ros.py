#!/usr/bin/env python3
"""Real Risk/Zone/Health/Supervisor nodes with explicitly synthetic context and inputs."""

import argparse
from copy import deepcopy
import json
import math
from pathlib import Path
import tempfile
import time
import traceback

import rclpy
from pp_msgs.msg import Object, ObjectArray, RiskState, SpeedRequest
from pp_planning.risk_node import RiskEvaluator
from pp_planning.risk_integration import RiskCoordinator
from check_zone_info_ros import Harness as MapHarness, route_map, obstacle_map, require


def person(x=45.0, y=0.0, vx=0.0, vy=0.0, confidence=0.9):
    obj = Object()
    obj.track_id, obj.class_name = 7, 'person'
    obj.position.x, obj.position.y = float(x), float(y)
    obj.velocity.x, obj.velocity.y = float(vx), float(vy)
    obj.confidence, obj.num_points, obj.age = confidence, 5, 3
    obj.distance = math.hypot(x-30.0, y)
    return obj


class Harness(MapHarness):
    def __init__(self, *, rule=False, profile=True, road=True):
        super().__init__()
        self.rule = rule
        self.risks, self.requests = [], []
        config = Path(__file__).resolve().parents[1] / 'src/pp_bringup/config/risk_evaluator.yaml'
        # Fixtures are explicit: NOT evidence of actual traffic rules or road edges.
        self.risk = RiskEvaluator(cli_args=['--ros-args', '--params-file', str(config)],
            rule_provider=lambda ego: self.rule,
            profile_provider=(lambda ego: (self.zone.geometry['rear_buffer'],
                self.zone.geometry['ego_half_width'], self.zone.get_parameter('occluder_source').value))
                if profile else None,
            road_provider=(lambda obj, ego: (2.0, 0.0)) if road else None)
        self.executor.add_node(self.risk)
        self.objects_pub = self.probe.create_publisher(ObjectArray, '/perception/objects', 20)
        self.probe.create_subscription(RiskState, '/planning/risk', self.risks.append, 20)
        self.probe.create_subscription(SpeedRequest, '/planning/speed_requests',
            lambda m: self.requests.append(m) if m.source == 'risk' else None, 20)
        self.spin(lambda: self.risk.route is not None and self.ego_pub.get_subscription_count() >= 4
                  and self.objects_pub.get_subscription_count() >= 1
                  and self.risk.request_pub.get_subscription_count() >= 3
                  and self.risk.state_pub.get_subscription_count() >= 1)
        require(self.probe.count_publishers('/planning/speed_requests') == 3,
                'Unexpected speed-request publisher; stop other nodes in this domain')

    def objects(self, ego, people):
        msg = ObjectArray()
        msg.header, msg.tick, msg.objects = deepcopy(ego.header), ego.tick, list(people)
        return msg

    def send(self, tick, route_s=30.0, *, people=(), camera=True, speed=0.0, xy=None, corrupt=None):
        ego = self.ego(tick)
        ego.route_s, ego.speed = float(route_s), float(speed)
        ego.pose.position.x, ego.pose.position.y = (float(route_s), 0.0) if xy is None else xy
        self.clock(ego)
        self.sensors(ego, camera=camera)
        self.ego_pub.publish(ego)
        if people is not None:
            msg = self.objects(ego, people)
            if corrupt:
                corrupt(msg)
            self.objects_pub.publish(msg)
        return ego

    def frame(self, tick, route_s=30.0, **kwargs):
        self.send(tick, route_s, **kwargs)
        return self.target(tick)

    def state(self, tick):
        self.spin(lambda: any(m.tick == tick for m in self.risks))
        return [m for m in self.risks if m.tick == tick][-1]

    def withheld(self, tick, **kwargs):
        target = self.frame(tick, **kwargs)
        require(target.speed == 0.0 and target.emergency, 'Missing risk did not stop')
        require(not any(m.tick == tick for m in self.requests + self.risks),
                'Unknown/invalid inputs became normal risk output')

    def result(self):
        result = super().result()
        result['risk_requests'] = [{'tick': m.tick, 'speed': m.speed,
            'emergency': m.emergency, 'reason': m.reason} for m in self.requests]
        result['risk_states'] = [{'tick': m.tick, 'decision': m.decision,
            'v_allowed': m.v_allowed, 'track_id': m.critical_track_id,
            'min_ttc': m.min_ttc, 'reason': m.reason} for m in self.risks]
        return result

    def close(self):
        self.executor.remove_node(self.risk)
        self.risk.destroy_node()
        super().close()


def run_case(name):
    h = Harness(rule=None if name == 'unknown_rule' else False,
                profile=name != 'unknown_profile', road=name != 'unknown_road_context')
    try:
        if name == 'known_empty_free':
            target = h.frame(1, 90.0)
            require(target.speed == 12.0 and not target.emergency, 'Wrong clear-path speed')
            require(h.state(1).decision == RiskState.FREE, 'Known empty not FREE')
        elif name == 'occlusion_cap':
            target = h.frame(1, 40.0)
            require(abs(target.speed - (math.sqrt(88.0)-4.0)) < 1e-6, 'Wrong occlusion cap')
            state = h.state(1)
            require(state.decision == RiskState.OCCLUSION_STOPPABLE and state.critical_track_id == 0,
                    'Map obstacle ID confused with track ID')
            require(state.header == h.ego(1).header and state.tick == 1, 'Output header mismatch')
        elif name == 'person_hold_and_release':
            for tick, people in ((1, [person()]), (2, []),
                                 (3, [person(y=3.0, vy=1.0)]), (4, [person(y=3.0, vy=1.0)])):
                target = h.frame(tick, people=people)
                state = h.state(tick)
                require(target.speed == (8.0 if tick == 4 else 0.0), 'Wrong yield/release sequence')
                require(state.decision == (RiskState.OCCLUSION_STOPPABLE if tick == 4
                                          else RiskState.PEDESTRIAN_YIELD), 'Wrong decision')
        elif name in ('low_quality_person', 'unknown_road_context'):
            obj = person(y=6.0, confidence=0.1 if name == 'low_quality_person' else 0.9)
            require(h.frame(1, people=[obj]).speed == 0.0, 'Uncertain person ignored')
            require(h.state(1).decision == RiskState.PEDESTRIAN_YIELD, 'Unknown person became FREE')
        elif name in ('missing_objects', 'unknown_rule', 'unknown_profile'):
            h.withheld(1, people=None if name == 'missing_objects' else ())
        elif name == 'invalid_objects':
            def frame(msg):
                msg.header.frame_id = 'base_link'
            def stamp(msg):
                msg.header.stamp.nanosec += 1
            def tick(msg):
                msg.tick += 100
            def duplicates(msg):
                msg.objects = [person(), person()]
            def nan(msg):
                msg.objects = [person(x=float('nan'))]
            for tick_id, corrupt in enumerate((frame, stamp, tick, duplicates, nan), 1):
                h.withheld(tick_id, corrupt=corrupt)
        elif name == 'sensor_drop':
            h.frame(1)
            for tick in range(2, 8):
                target = h.frame(tick, camera=False, people=None)
                h.spin(lambda: any(m.tick == tick for m in h.requests))
                require(target.speed == 0.0 and not target.emergency, 'Sensor loss became hard braking')
                require(not any(m.tick == tick for m in h.risks), 'Degraded input became RiskState')
            require(h.health[-1].sensors[0].ticks_since_last == 6, 'Wrong missing-sensor count')
        elif name == 'rule_stop_and_emergency':
            h.rule = True
            target = h.frame(1)
            require(target.speed == 0.0 and not target.emergency and not h.risks,
                    'Rule stop misclassified as FREE or hard braking')
            target = h.frame(2, 40.0, speed=6.0)
            require(target.speed == 0.0 and target.emergency, 'Emergency OR was masked')
        elif name == 'rotated_projection':
            route = route_map()
            for pose, y in zip(route.poses, (20.0, 120.0)):
                pose.pose.position.x, pose.pose.position.y = 10.0, y
            h.route_pub.publish(route)
            h.obstacle_pub.publish(obstacle_map(empty=True))
            h.flush()
            target = h.frame(1, xy=(10.0, 50.0), people=[person(x=7.0, y=65.0, vx=1.0)])
            require(target.speed == 0.0 and h.state(1).critical_track_id == 7, 'Wrong map/Frenet conversion')
            require(h.state(1).min_ttc == 1000000.0, 'Entry time presented as collision TTC')
        elif name == 'late_start_rear':
            target = h.frame(1, 54.0)
            require(len(h.info(1).occlusions) == 1, 'Producer dropped candidate before rear clearance')
            require(target.speed == 0.0 and not target.emergency and not h.risks,
                    'Starting beside uncleared obstacle became FREE')
        elif name == 'late_objects_duplicate_ego':
            ego = h.send(1, people=None)
            started = time.monotonic()
            while time.monotonic()-started < 0.9:
                h.ego_pub.publish(ego)
                h.flush(0.03)
            require(h.target(1).emergency, 'Duplicates renewed response deadline')
            h.objects_pub.publish(h.objects(ego, ()))
            h.flush(0.05)
            require(not h.requests and not h.risks, 'Expired tick reopened')
        elif name == 'ambiguous_route':
            route = route_map()
            route.poses.append(deepcopy(route.poses[0]))
            h.route_pub.publish(route)
            h.flush()
            h.withheld(1)
        elif name == 'provider_failure':
            def failed(ego):
                raise RuntimeError('TEST_PROVIDER_FAILURE')
            h.risk.rule_provider = failed
            h.withheld(1)
        elif name == 'slow_evaluation':
            original = RiskCoordinator.evaluate
            def slow(core, tick, ego_s, speed, zone, objects, rules, **kwargs):
                if zone is not None:
                    time.sleep(0.65)
                return original(core, tick, ego_s, speed, zone, objects, rules, **kwargs)
            RiskCoordinator.evaluate = slow
            try:
                h.withheld(1)
            finally:
                RiskCoordinator.evaluate = original
        return h.result()
    finally:
        h.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root', type=Path, default=Path.home() / 'pp_notes/day5')
    args = parser.parse_args()
    args.output_root.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='risk_ros_', dir=args.output_root))
    names = ('known_empty_free', 'occlusion_cap', 'person_hold_and_release', 'low_quality_person',
             'missing_objects', 'invalid_objects', 'sensor_drop', 'unknown_rule', 'unknown_profile',
             'rule_stop_and_emergency', 'rotated_projection', 'late_start_rear',
             'late_objects_duplicate_ego', 'unknown_road_context', 'ambiguous_route',
             'provider_failure', 'slow_evaluation')
    cases = []
    for name in names:
        case = {'name': name, 'status': 'failed'}
        try:
            case['observations'] = run_case(name)
            case['status'] = 'passed'
            print(f'PASS {name}', flush=True)
        except Exception as error:
            case['error'], case['traceback'] = str(error), traceback.format_exc()
            print(case['traceback'], flush=True)
            if rclpy.ok():
                rclpy.shutdown()
        cases.append(case)
    passed = all(c['status'] == 'passed' for c in cases)
    (out / 'summary.json').write_text(json.dumps({'status': 'passed' if passed else 'failed',
        'scope': 'Synthetic ROS protocol; rules/road context are fixtures, no vehicle validation',
        'cases': cases}, ensure_ascii=False, indent=2, allow_nan=False) + '\n')
    print(f'RESULT_DIR={out}', flush=True)
    print('RISK_ROS_CHECK_PASS' if passed else 'RISK_ROS_CHECK_FAIL', flush=True)
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
