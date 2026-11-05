#!/usr/bin/env python3
"""Step through the D7-2 synthetic bag and recompute outputs in five real ROS nodes."""
import argparse
from collections import Counter, defaultdict
from copy import deepcopy
import csv
import hashlib
import json
from pathlib import Path
import tempfile
import time
import traceback

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rosidl_runtime_py.utilities import get_message
from pp_tracking.fusion_node import FusionTracker
from pp_tracking.fusion_distance_core import Plane
from pp_tracking.fusion_tracking_core import FootEvidence
from pp_safety.health_node import HealthMonitor
from pp_planning.supervisor_node import Supervisor
from pp_planning.zone_info_node import ZoneInfoManager
from pp_planning.risk_node import RiskEvaluator
from check_bag_roundtrip import TOPICS, LATCHED, qos, digest, read_bag, validate
from check_fusion_ros import require


INPUTS = LATCHED | {'/clock', '/ego/state', '/ego/camera/front/image_raw',
    '/ego/camera/front/camera_info', '/ego/lidar/points', '/perception/detections', '/system/reset'}
OUTPUTS = set(TOPICS)-INPUTS
EXACT = OUTPUTS-{'/perception/fusion_status'}
SCOPE = 'Synthetic recording and recorded-message replay only'


def choose_bag(root, explicit):
    candidates = [explicit.parent] if explicit else sorted(
        root.glob('bag_roundtrip_*'), key=lambda p: p.stat().st_mtime, reverse=True)
    for folder in candidates:
        summary = folder/'summary.json'
        if not summary.is_file():
            continue
        report = json.loads(summary.read_text())
        bag = explicit if explicit else folder/'synthetic_chain'
        if (report.get('status') == 'passed' and report.get('scope') == SCOPE
                and report.get('inference_rerun') is False
                and report.get('context') == 'Synthetic flat ground, confirmed feet, rule=False, road=(2m,0m)'
                and (bag/'metadata.yaml').is_file()):
            return bag.resolve()
    raise RuntimeError('No passed D7-2 bag found. Supply --bag RESULT_DIR/synthetic_chain')


def prepare(bag, repo):
    manifest = json.loads((bag.parent/'source_hashes.json').read_text())
    source_files = {n: h for n, h in manifest.items() if n.startswith('src/')}
    require(bool(source_files), 'Recorded source/config manifest is empty')
    for name, expected in source_files.items():
        path = (repo/name).resolve()
        require(path.is_relative_to(repo) and path.is_file()
                and hashlib.sha256(path.read_bytes()).hexdigest() == expected,
                'Source/config changed since recording: '+name)
    rows, _ = read_bag(bag)
    validate(rows)
    grouped = defaultdict(list)
    resets, current_tick = defaultdict(list), None
    for topic, message, _ in rows:
        grouped[topic].append(message)
        if topic == '/ego/state':
            current_tick = message.tick
        elif topic == '/system/reset':
            require(current_tick is not None, 'Reset has no preceding Ego tick')
            resets[current_tick].append(message)
    require(dict((t, len(v)) for t, v in resets.items()) == {2: 1, 8: 1},
            'Reset association differs from the supported synthetic case')
    require(all(len(grouped[t]) == 1 for t in LATCHED), 'Static input changed within bag')
    return rows, grouped, resets


class Recompute:
    def __init__(self):
        rclpy.init(args=[])
        self.nodes, self.received = [], defaultdict(list)
        self.executor = SingleThreadedExecutor()
        self.probe = rclpy.create_node('bag_input_recompute')
        self.executor.add_node(self.probe)
        try:
            self.pubs = {t: self.probe.create_publisher(get_message(TOPICS[t]), t, qos(t, True))
                         for t in sorted(INPUTS)}
            for topic, typename in TOPICS.items():
                self.probe.create_subscription(get_message(typename), topic,
                    lambda m, t=topic: self.received[t].append(m), qos(topic, True))
            config = Path(__file__).resolve().parents[1]/'src/pp_bringup/config'
            def configured(kind, filename, **kwargs):
                node = kind(cli_args=['--ros-args', '--params-file', str(config/filename)], **kwargs)
                self.nodes.append(node)
                self.executor.add_node(node)
                return node
            self.fusion = configured(FusionTracker, 'fusion_tracker.yaml',
                ground_provider=lambda ego: Plane((0.0, 0.0, 1.0), 0.0),
                feet_provider=lambda ego, det: [FootEvidence(True, True)]*len(det.detections),
                scope='synthetic_bag_recompute')
            for kind in (HealthMonitor, Supervisor):
                node = kind(parameter_overrides=[Parameter('use_sim_time', value=True)])
                self.nodes.append(node)
                self.executor.add_node(node)
            self.zone = configured(ZoneInfoManager, 'zone_manager.yaml')
            self.risk = configured(RiskEvaluator, 'risk_evaluator.yaml',
                rule_provider=lambda ego: False,
                profile_provider=lambda ego: (self.zone.geometry['rear_buffer'],
                    self.zone.geometry['ego_half_width'], self.zone.get_parameter('occluder_source').value),
                road_provider=lambda obj, ego: (2.0, 0.0))
            required = {'/clock': 6, '/ego/state': 6, '/ego/camera/front/image_raw': 3,
                '/ego/camera/front/camera_info': 2, '/ego/lidar/points': 3,
                '/perception/detections': 2, '/tf_static': 2, '/map/zones': 2,
                '/map/route': 3, '/map/static_obstacles': 2, '/system/reset': 2}
            self.wait(lambda: all(self.pubs[t].get_subscription_count() >= n for t, n in required.items()), 5)
            self.wait(lambda: all(self.probe.count_publishers(t) == (2 if t == '/planning/speed_requests' else 1)
                                 for t in OUTPUTS), 5)
            self.audit()
        except Exception:
            self.close()
            raise

    def wait(self, predicate, timeout=3):
        end = time.monotonic()+timeout
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.003)
            if predicate():
                return
        raise RuntimeError('Timed out during stepped bag recomputation')

    def audit(self):
        advertised = {t for t, _ in self.probe.get_publisher_names_and_types_by_node(
            self.probe.get_name(), self.probe.get_namespace())}
        require(not advertised & OUTPUTS, 'Input player advertised a recorded output')
        for topic in OUTPUTS:
            expected = {'zone_manager', 'risk_evaluator'} if topic == '/planning/speed_requests' else {
                '/perception/objects': 'fusion_tracker', '/perception/fusion_status': 'fusion_tracker',
                '/system/health': 'health_monitor', '/planning/zone_info': 'zone_manager',
                '/planning/risk': 'risk_evaluator', '/control/target_speed': 'supervisor',
                '/system/mode': 'supervisor'}[topic]
            expected = {expected} if isinstance(expected, str) else expected
            endpoints = self.probe.get_publishers_info_by_topic(topic)
            require(len(endpoints) == len(expected) and {e.node_name for e in endpoints} == expected,
                    'Unexpected output publisher: '+topic)
        require(all(self.probe.count_publishers(t) == 1 for t in INPUTS), 'Other input publishers remain')

    def publish(self, topic, message):
        require(topic in INPUTS, 'Recorded outputs cannot be published: '+topic)
        self.pubs[topic].publish(message)

    def run(self, grouped, resets):
        def ns(stamp):
            return stamp.sec*1_000_000_000+stamp.nanosec
        for topic in sorted(LATCHED):
            self.publish(topic, grouped[topic][0])
        self.wait(lambda: self.zone.map_received and self.zone.route_msg is not None
                  and self.zone.obstacle_msg is not None and self.risk.route is not None
                  and self.fusion.buffer.can_transform('camera_front_optical', 'lidar_top', rclpy.time.Time()))
        by_stamp = {t: {ns(m.header.stamp): m for m in grouped[t]} for t in (
            '/ego/camera/front/image_raw', '/ego/camera/front/camera_info',
            '/ego/lidar/points', '/perception/detections')}
        clocks = {ns(m.clock): m for m in grouped['/clock']}
        for ego in sorted(grouped['/ego/state'], key=lambda m: m.tick):
            stamp = ns(ego.header.stamp)
            self.publish('/clock', clocks[stamp])
            self.wait(lambda: all(n.get_clock().now().nanoseconds == stamp for n in self.nodes))
            self.publish('/ego/state', ego)
            for topic, messages in by_stamp.items():
                self.publish(topic, messages[stamp])
            self.wait(lambda: any(m.tick == ego.tick for m in self.received['/control/target_speed'])
                      and any(m.tick == ego.tick for m in self.received['/system/mode'])
                      and any(any(v.key == 'tick' and v.value == str(ego.tick) for s in m.status for v in s.values)
                              for m in self.received['/perception/fusion_status']))
            joined = EXACT-{'/control/target_speed', '/system/mode'}
            self.wait(lambda: all(sum(m.tick == ego.tick for m in self.received[t]) ==
                                  sum(m.tick == ego.tick for m in grouped[t]) for t in joined))
            for reset in resets.get(ego.tick, []):
                count = len(self.received['/system/mode'])
                self.publish('/system/reset', reset)
                self.wait(lambda: any('RESET_' in m.reason for m in self.received['/system/mode'][count:]))
                if ego.tick == 8:
                    self.wait(lambda: any(m.tick == 8 and not m.emergency for m in self.received['/control/target_speed']))
        self.wait(lambda: all(len(self.received[t]) == len(grouped[t]) for t in TOPICS))
        self.audit()
        return self.received

    def close(self):
        self.executor.shutdown()
        for node in self.nodes:
            node.destroy_node()
        self.probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def compare(expected, actual):
    for topic in EXACT:
        require(Counter(digest(topic, m) for m in expected[topic]) ==
                Counter(digest(topic, m) for m in actual[topic]), 'Recomputed values differ: '+topic)
    def diagnostics(messages):
        return Counter((m.header.stamp.sec, m.header.stamp.nanosec, m.header.frame_id,
            s.level, s.message, tuple((v.key, v.value) for v in s.values if v.key != 'scope'))
            for m in messages for s in m.status)
    require(diagnostics(expected['/perception/fusion_status']) ==
            diagnostics(actual['/perception/fusion_status']), 'Fusion diagnostic reasons differ')


def save_trace(out, received):
    lookup = {t: {m.tick: m for m in received[t]} for t in (
        '/ego/state', '/perception/objects', '/planning/risk', '/control/target_speed', '/system/mode')}
    frames = []
    for tick in sorted(lookup['/ego/state']):
        objects = lookup['/perception/objects'].get(tick)
        obj = objects.objects[0] if objects is not None and objects.objects else None
        risk = lookup['/planning/risk'].get(tick)
        target, mode = lookup['/control/target_speed'][tick], lookup['/system/mode'][tick]
        ego = lookup['/ego/state'][tick]
        risk_name = next((n for n in ('FREE', 'OCCLUSION_STOPPABLE', 'OCCLUSION_PASS_FIRST', 'PEDESTRIAN_YIELD')
                          if getattr(risk, n) == risk.decision), None) if risk else None
        mode_name = next(n for n in ('NORMAL', 'SCHOOL_ZONE', 'MRM', 'MRC', 'DEGRADED')
                         if getattr(mode, n) == mode.mode)
        frames.append(dict(tick=tick, stamp_ns=ego.header.stamp.sec*1_000_000_000+ego.header.stamp.nanosec,
            object_count=len(objects.objects) if objects is not None else None,
            track_id=obj.track_id if obj else None, x_m=obj.position.x if obj else None,
            y_m=obj.position.y if obj else None, vx_mps=obj.velocity.x if obj else None,
            vy_mps=obj.velocity.y if obj else None, risk=risk_name,
            target_mps=target.speed, emergency=target.emergency, mode=mode_name, reason=mode.reason))
    (out/'frames.json').write_text(json.dumps(frames, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    with (out/'ticks.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(frames[0]))
        writer.writeheader()
        writer.writerows(frames)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--notes-root', type=Path, default=Path.home()/'pp_notes/day7')
    parser.add_argument('--bag', type=Path)
    args = parser.parse_args()
    args.notes_root.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='bag_recompute_', dir=args.notes_root))
    report = dict(status='failed', scope='Stepped synthetic bag input recomputation in five ROS nodes',
                  inference_rerun=True, yolo_inference=False, real_sensor_accuracy_verified=False,
                  original_receipt_timing_reproduced=False)
    try:
        bag = choose_bag(args.notes_root, args.bag.resolve() if args.bag else None)
        print('SOURCE_BAG='+str(bag), flush=True)
        rows, grouped, resets = prepare(bag, Path(__file__).resolve().parents[1])
        report['source_bag'] = str(bag)
        print('PASS source_bag_and_versions', flush=True)
        player = Recompute()
        try:
            for topic in OUTPUTS:
                try:
                    player.publish(topic, grouped[topic][0])
                except RuntimeError:
                    continue
                raise RuntimeError('Recorded output was allowed: '+topic)
            print('PASS recorded_outputs_blocked', flush=True)
            actual = player.run(grouped, resets)
            require(Counter(digest(t, m) for t, m, _ in rows if t in INPUTS) ==
                    Counter(digest(t, m) for t in INPUTS for m in actual[t]), 'Input messages changed')
            print('PASS bag_inputs_unchanged', flush=True)
            save_trace(out, actual)
            compare(grouped, actual)
            print('PASS recomputed_outputs_match', flush=True)
            changed = dict(actual)
            changed['/control/target_speed'] = deepcopy(actual['/control/target_speed'])
            changed['/control/target_speed'][-1].speed += 1.0
            try:
                compare(grouped, changed)
            except RuntimeError:
                print('PASS changed_target_rejected', flush=True)
            else:
                raise RuntimeError('Changed result was accepted')
            report.update(status='passed', ticks=21, input_topics=len(INPUTS),
                          output_topics=len(OUTPUTS), counts={t: len(v) for t, v in actual.items()})
        finally:
            player.close()
    except Exception:
        report['traceback'] = traceback.format_exc()
        print(report['traceback'], flush=True)
    (out/'summary.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    print('RESULT_DIR='+str(out), flush=True)
    print('BAG_RECOMPUTE_CHECK_PASS' if report['status'] == 'passed' else 'BAG_RECOMPUTE_CHECK_FAIL', flush=True)
    return 0 if report['status'] == 'passed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
