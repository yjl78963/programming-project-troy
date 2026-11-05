#!/usr/bin/env python3
"""Run the existing synthetic publisher and verify both ROS topic streams."""

import argparse
from datetime import datetime, timezone
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import tempfile
import time


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def verify_case(publisher_class, case):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from pp_msgs.msg import Detection2DArray, EgoState

    count, rate = 8, 2.0
    publisher = probe = executor = None
    states, detections = {}, {}
    rclpy.init(args=[])
    try:
        probe = rclpy.create_node('synthetic_input_checker')
        qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
        state_sub = probe.create_subscription(
            EgoState, '/ego/state', lambda m: states.__setitem__(m.tick, m), qos)
        detection_sub = probe.create_subscription(
            Detection2DArray, '/perception/detections',
            lambda m: detections.__setitem__(m.tick, m), qos)
        publisher = publisher_class(case=case, rate=rate, ticks=count)
        executor = SingleThreadedExecutor()
        executor.add_node(probe)
        executor.add_node(publisher)
        deadline = time.monotonic() + 12.0
        while rclpy.ok() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
            if publisher.finished and len(states) >= count and len(detections) >= count:
                break

        require(publisher.finished, 'Publisher did not finish within 12 seconds')
        require(probe.count_publishers('/ego/state') == 1,
                'Expected exactly one /ego/state publisher; stop other test nodes')
        require(probe.count_publishers('/perception/detections') == 1,
                'Expected exactly one detections publisher; stop other test nodes')
        expected = set(range(1, count + 1))
        require(set(states) == expected,
                f'Ego ticks: expected 1..8, received {sorted(states)}')
        require(set(detections) == expected,
                f'Detection ticks: expected 1..8, received {sorted(detections)}')
        rows, previous_stamp = [], None
        for tick in sorted(expected):
            ego, detection = states[tick], detections[tick]
            stamp = (ego.header.stamp.sec, ego.header.stamp.nanosec)
            require(ego.header.stamp == detection.header.stamp,
                    f'tick {tick}: timestamps differ')
            require(stamp > (0, 0), f'tick {tick}: empty timestamp')
            require(previous_stamp is None or stamp > previous_stamp,
                    f'tick {tick}: timestamp did not advance')
            previous_stamp = stamp
            require(ego.header.frame_id == 'map', f'tick {tick}: wrong ego frame')
            require(detection.header.frame_id == 'camera_front_optical',
                    f'tick {tick}: wrong detection frame')
            require(math.isclose(ego.speed, 5.0, abs_tol=1e-6),
                    f'tick {tick}: expected speed 5m/s')
            expected_x = (tick - 1) * 5.0 / rate
            require(math.isclose(ego.route_s, expected_x, abs_tol=1e-6)
                    and math.isclose(ego.pose.position.x, expected_x, abs_tol=1e-6),
                    f'tick {tick}: wrong synthetic position')
            require(math.isclose(ego.pose.orientation.w, 1.0, abs_tol=1e-6),
                    f'tick {tick}: wrong orientation')
            box_count = 0 if case == 'nominal' else 1
            require(len(detection.detections) == box_count,
                    f'tick {tick}: expected {box_count} detection boxes')
            if case == 'person':
                box = detection.detections[0]
                require(box.class_name == 'person'
                        and math.isclose(box.score, 0.9, abs_tol=1e-6)
                        and (box.x_min, box.y_min, box.x_max, box.y_max)
                        == (580.0, 240.0, 700.0, 680.0),
                        f'tick {tick}: wrong synthetic person box')
            rows.append({'tick': tick, 'stamp': list(stamp),
                         'speed_mps': ego.speed, 'x_m': ego.pose.position.x,
                         'detections': len(detection.detections)})
        return rows
    finally:
        if executor is not None:
            executor.shutdown()
        if publisher is not None:
            publisher.destroy_node()
        if probe is not None:
            probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--publisher', type=Path,
                        default=Path(__file__).resolve().with_name('publish_test_inputs.py'))
    parser.add_argument('--output-root', type=Path,
                        default=Path.home() / 'pp_notes' / 'day2')
    parser.add_argument('--label', default='laptop')
    args = parser.parse_args()
    args.output_root.mkdir(parents=True, exist_ok=True)
    run_dir = Path(tempfile.mkdtemp(prefix='synthetic_check_', dir=args.output_root))
    report = {'observed_at_utc': datetime.now(timezone.utc).isoformat(),
              'execution_label': args.label,
              'ros_domain_id': os.environ.get('ROS_DOMAIN_ID', '0'),
              'publisher_file': str(args.publisher.resolve()), 'cases': [],
              'scope': 'Synthetic ROS communication; not CARLA or safety validation'}
    try:
        report['publisher_sha256'] = hashlib.sha256(args.publisher.read_bytes()).hexdigest()
        spec = importlib.util.spec_from_file_location('synthetic_publisher_under_test', args.publisher)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        for case in ('nominal', 'person'):
            result = {'case': case, 'status': 'failed'}
            try:
                result['messages'] = verify_case(module.TestInputPublisher, case)
                result['status'] = 'passed'
                print(f'PASS {case}: 8/8 tick pairs, stamps/frames/values OK', flush=True)
            except Exception as error:
                result['error'] = f'{type(error).__name__}: {error}'
                print(f'FAIL {case}: {result["error"]}', flush=True)
            report['cases'].append(result)
    except (Exception, KeyboardInterrupt) as error:
        report['error'] = f'{type(error).__name__}: {error}'
        print(f'FAIL: {report["error"]}', flush=True)
    passed = (len(report['cases']) == 2
              and all(c['status'] == 'passed' for c in report['cases'])
              and 'error' not in report)
    report['status'] = 'passed' if passed else 'failed'
    (run_dir / 'summary.json').write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    lines = ['# D2 synthetic input check', '', f'Execution: {args.label}',
             f'Status: {report["status"]}',
             'Scope: synthetic ROS communication only; not vehicle safety.', '']
    lines.extend(f'- {c["case"]}: {c["status"]} {c.get("error", "")}'.rstrip()
                 for c in report['cases'])
    if 'error' in report:
        lines.append(report['error'])
    (run_dir / 'summary.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    print(f'RESULT_DIR={run_dir}', flush=True)
    print('SYNTHETIC_CHECK_PASS' if passed else 'SYNTHETIC_CHECK_FAIL', flush=True)
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
