#!/usr/bin/env python3
"""Synthetic-only bag recomputation with five separate ROS worker processes."""
import argparse
from collections import Counter, defaultdict
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rosidl_runtime_py.utilities import get_message
import yaml
from check_bag_recompute import (INPUTS, OUTPUTS, EXACT, Recompute, choose_bag, prepare,
    compare, save_trace, FusionTracker, HealthMonitor, Supervisor, ZoneInfoManager,
    RiskEvaluator, Plane, FootEvidence)
from check_bag_roundtrip import TOPICS, LATCHED, qos, digest
from check_fusion_ros import require

ROLES = ('fusion_tracker', 'health_monitor', 'zone_manager', 'risk_evaluator', 'supervisor')
STATUS_TOPIC = '/test/multiprocess/status'


def worker(role):
    rclpy.init(args=[])
    node = None
    config = Path(__file__).resolve().parents[1]/'src/pp_bringup/config'
    def configured(kind, filename, **kwargs):
        return kind(cli_args=['--ros-args', '--params-file', str(config/filename)], **kwargs)
    def interrupted(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupted)
    try:
        if role == 'fusion_tracker':
            node = configured(FusionTracker, 'fusion_tracker.yaml',
                ground_provider=lambda ego: Plane((0.0, 0.0, 1.0), 0.0),
                feet_provider=lambda ego, det: [FootEvidence(True, True)]*len(det.detections),
                scope='synthetic_multiprocess')
        elif role == 'zone_manager':
            node = configured(ZoneInfoManager, 'zone_manager.yaml')
        elif role == 'risk_evaluator':
            p = yaml.safe_load((config/'zone_manager.yaml').read_text())['zone_manager']['ros__parameters']
            node = configured(RiskEvaluator, 'risk_evaluator.yaml',
                rule_provider=lambda ego: False,
                profile_provider=lambda ego: (p['occlusion_rear_buffer'], p['ego_half_width'], p['occluder_source']),
                road_provider=lambda obj, ego: (2.0, 0.0))
        else:
            kind = HealthMonitor if role == 'health_monitor' else Supervisor
            node = kind(parameter_overrides=[Parameter('use_sim_time', value=True)])
        publisher = node.create_publisher(DiagnosticArray, STATUS_TOPIC, 10)
        previous = None
        def status():
            nonlocal previous
            ready = True
            if role == 'fusion_tracker':
                ready = node.buffer.can_transform('camera_front_optical', 'lidar_top', rclpy.time.Time())
            elif role == 'zone_manager':
                ready = node.map_received and node.route_msg is not None and node.obstacle_msg is not None
            elif role == 'risk_evaluator':
                ready = node.route is not None
            signature = node.get_clock().now().nanoseconds, ready
            if signature == previous or publisher.get_subscription_count() < 1:
                return
            message = DiagnosticStatus(name=role, hardware_id='synthetic_test_only', message='WORKER_STATUS',
                values=[KeyValue(key='pid', value=str(os.getpid())),
                        KeyValue(key='clock_ns', value=str(signature[0])),
                        KeyValue(key='ready', value=str(bool(ready)))])
            publisher.publish(DiagnosticArray(status=[message]))
            previous = signature
        node.create_timer(0.01, status, clock=Clock(clock_type=ClockType.STEADY_TIME))
        print('SYNTHETIC_WORKER='+role+' PID='+str(os.getpid()), flush=True)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


class MultiReplay(Recompute):
    def __init__(self, out):
        rclpy.init(args=[])
        self.jobs, self.statuses, self.received = {}, {}, defaultdict(list)
        self.executor = SingleThreadedExecutor()
        self.probe = rclpy.create_node('multiprocess_bag_input')
        self.executor.add_node(self.probe)
        try:
            self.pubs = {t: self.probe.create_publisher(get_message(TOPICS[t]), t, qos(t, True))
                         for t in sorted(INPUTS)}
            for topic, typename in TOPICS.items():
                self.probe.create_subscription(get_message(typename), topic,
                    lambda message, t=topic: self.received[t].append(message), qos(topic, True))
            self.probe.create_subscription(DiagnosticArray, STATUS_TOPIC, self.on_status, 20)
            for role in ROLES:
                with (out/(role+'.log')).open('w') as log:
                    self.jobs[role] = subprocess.Popen([sys.executable, '-u', str(Path(__file__).resolve()),
                        '--worker', role, '--synthetic'], stdout=log, stderr=subprocess.STDOUT)
            required = {'/clock': 6, '/ego/state': 6, '/ego/camera/front/image_raw': 3,
                '/ego/camera/front/camera_info': 2, '/ego/lidar/points': 3,
                '/perception/detections': 2, '/tf_static': 2, '/map/zones': 2,
                '/map/route': 3, '/map/static_obstacles': 2, '/system/reset': 2}
            self.wait(lambda: len(self.statuses) == 5
                      and all(self.pubs[t].get_subscription_count() >= n for t, n in required.items())
                      and all(self.probe.count_publishers(t) == (2 if t == '/planning/speed_requests' else 1)
                              for t in OUTPUTS), 15)
            self.audit()
            require(len({p.pid for p in self.jobs.values()}) == 5
                    and all(p.pid != os.getpid() for p in self.jobs.values()), 'Workers share a process')
        except BaseException:
            self.close()
            raise

    def on_status(self, message):
        for status in message.status:
            values = {v.key: v.value for v in status.values}
            require(status.name in self.jobs and int(values['pid']) == self.jobs[status.name].pid,
                    'Unexpected worker status publisher')
            self.statuses[status.name] = (int(values['clock_ns']), values['ready'] == 'True')

    def alive(self):
        for role, process in self.jobs.items():
            require(process.poll() is None, 'Worker exited: '+role+'; see '+role+'.log')
        return True

    def wait(self, predicate, timeout=3):
        return super().wait(lambda: self.alive() and predicate(), timeout)

    def audit(self):
        last_error = None
        def ready():
            nonlocal last_error
            try:
                super(MultiReplay, self).audit()
                return True
            except RuntimeError as error:
                last_error = str(error)
                return False
        try:
            self.wait(ready, 5)
        except RuntimeError as error:
            raise RuntimeError(str(error)+'; graph='+str(last_error)) from error

    def run(self, grouped, resets):
        def ns(stamp):
            return stamp.sec*1_000_000_000+stamp.nanosec
        for topic in sorted(LATCHED):
            self.publish(topic, grouped[topic][0])
        self.wait(lambda: len(self.statuses) == 5 and all(ready for _, ready in self.statuses.values()), 5)
        by_stamp = {t: {ns(m.header.stamp): m for m in grouped[t]} for t in (
            '/ego/camera/front/image_raw', '/ego/camera/front/camera_info',
            '/ego/lidar/points', '/perception/detections')}
        clocks = {ns(m.clock): m for m in grouped['/clock']}
        for ego in sorted(grouped['/ego/state'], key=lambda m: m.tick):
            stamp = ns(ego.header.stamp)
            self.publish('/clock', clocks[stamp])
            self.wait(lambda: all(value[0] == stamp for value in self.statuses.values()))
            self.publish('/ego/state', ego)
            for topic, messages in by_stamp.items():
                self.publish(topic, messages[stamp])
            self.wait(lambda: any(m.tick == ego.tick for m in self.received['/control/target_speed'])
                      and any(m.tick == ego.tick for m in self.received['/system/mode'])
                      and any(any(v.key == 'tick' and v.value == str(ego.tick) for s in m.status for v in s.values)
                              for m in self.received['/perception/fusion_status']))
            joined = EXACT-{'/control/target_speed', '/system/mode'}
            try:
                self.wait(lambda: all(sum(m.tick == ego.tick for m in self.received[t]) ==
                                      sum(m.tick == ego.tick for m in grouped[t]) for t in joined))
            except RuntimeError as error:
                details = {t: (sum(m.tick == ego.tick for m in self.received[t]),
                               sum(m.tick == ego.tick for m in grouped[t])) for t in joined}
                diagnostics = [s.message for m in self.received['/perception/fusion_status'] for s in m.status]
                raise RuntimeError(f'tick={ego.tick}; actual/expected={details}; fusion={diagnostics}') from error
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
        for process in self.jobs.values():
            if process.poll() is None:
                process.terminate()
        deadline = time.monotonic()+5
        for process in self.jobs.values():
            try:
                process.wait(timeout=max(0.05, deadline-time.monotonic()))
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=3)
        self.executor.shutdown()
        self.probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--worker', choices=ROLES, help=argparse.SUPPRESS)
    parser.add_argument('--synthetic', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--notes-root', type=Path, default=Path.home()/'pp_notes/day7')
    parser.add_argument('--bag', type=Path)
    args = parser.parse_args()
    if args.worker:
        if not args.synthetic:
            parser.error('Workers require explicit --synthetic')
        worker(args.worker)
        return 0
    args.notes_root.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='multiprocess_', dir=args.notes_root))
    report = dict(status='failed', scope='Stepped synthetic bag recomputation in five OS processes',
                  yolo_inference=False, real_sensor_accuracy_verified=False,
                  original_receipt_timing_reproduced=False)
    try:
        bag = choose_bag(args.notes_root, args.bag.resolve() if args.bag else None)
        print('SOURCE_BAG='+str(bag), flush=True)
        rows, grouped, resets = prepare(bag, Path(__file__).resolve().parents[1])
        print('PASS source_bag_and_versions', flush=True)
        player = MultiReplay(out)
        try:
            report['worker_pids'] = {n: p.pid for n, p in player.jobs.items()}
            print('WORKER_PIDS='+json.dumps(report['worker_pids']), flush=True)
            print('PASS five_worker_processes', flush=True)
            actual = player.run(grouped, resets)
            require(Counter(digest(t, m) for t, m, _ in rows if t in INPUTS) ==
                    Counter(digest(t, m) for t in INPUTS for m in actual[t]), 'Input values/counts changed')
            print('PASS inputs_only_recomputed', flush=True)
            save_trace(out, actual)
            compare(grouped, actual)
            print('PASS multiprocess_outputs_match', flush=True)
            report.update(source_bag=str(bag), ticks=21, input_topics=len(INPUTS),
                          output_topics=len(OUTPUTS), counts={t: len(v) for t, v in actual.items()})
            player.jobs['risk_evaluator'].terminate()
            player.jobs['risk_evaluator'].wait(timeout=5)
            try:
                player.wait(lambda: False, 0.1)
            except RuntimeError as error:
                require('Worker exited: risk_evaluator' in str(error), 'Wrong worker exit diagnosis')
                print('PASS worker_exit_detected', flush=True)
            else:
                raise RuntimeError('Worker exit was not detected')
        finally:
            player.close()
        require(all(p.poll() is not None for p in player.jobs.values()), 'Worker cleanup incomplete')
        print('PASS worker_cleanup', flush=True)
        report['status'] = 'passed'
    except Exception:
        import traceback
        report['traceback'] = traceback.format_exc()
        print(report['traceback'], flush=True)
    (out/'summary.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    print('RESULT_DIR='+str(out), flush=True)
    print('MULTIPROCESS_CHECK_PASS' if report['status'] == 'passed' else 'MULTIPROCESS_CHECK_FAIL', flush=True)
    return 0 if report['status'] == 'passed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
