#!/usr/bin/env python3
"""Check the real stub supervisor over ROS topics, without CARLA.

Run from a sourced workspace, with other test publishers/stubs stopped.
The script owns and cleans up its supervisor and probe nodes. A nonzero exit
status means failure; optional JSON reports are created without overwriting.
"""

import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys
import time


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--speed', type=float, default=5.0, help='Stub speed, m/s')
    parser.add_argument('--expected-speed', type=float, default=None,
                        help='Expected output; defaults to --speed')
    parser.add_argument('--timeout', type=float, default=15.0, help='Overall timeout, seconds')
    parser.add_argument('--report', type=Path, help='Create a new JSON report at this path')
    args = parser.parse_args()
    for name in ('speed', 'expected_speed', 'timeout'):
        value = getattr(args, name)
        if value is not None and (not math.isfinite(value) or value < 0):
            parser.error(f'{name} must be finite and nonnegative')
    if args.timeout == 0:
        parser.error('timeout must be positive')
    return args


def check_roundtrip(args, report):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from pp_bridge.stub_supervisor import QOS_TICK, StubSupervisor
    from pp_msgs.msg import EgoState, TargetSpeed

    supervisor = probe = executor = None
    rclpy.init(args=['--ros-args', '-p', f'speed:={args.speed}'])
    try:
        supervisor = StubSupervisor()
        probe = rclpy.create_node('stub_roundtrip_probe')
        publisher = probe.create_publisher(EgoState, '/ego/state', QOS_TICK)
        received = {}

        def on_target(message):
            received[message.tick] = message

        subscription = probe.create_subscription(
            TargetSpeed, '/control/target_speed', on_target, QOS_TICK)
        executor = SingleThreadedExecutor()
        executor.add_node(supervisor)
        executor.add_node(probe)
        deadline = time.monotonic() + args.timeout
        expected_speed = args.speed if args.expected_speed is None else args.expected_speed
        for tick in (42, 43, 44):
            state = EgoState()
            state.tick = tick
            state.header.frame_id = 'map'
            state.header.stamp.sec = 10
            state.header.stamp.nanosec = tick * 1000
            while tick not in received and time.monotonic() < deadline:
                publisher.publish(state)
                executor.spin_once(timeout_sec=0.05)
            if tick not in received:
                raise RuntimeError(f'tick {tick}: no response within {args.timeout:g}s')
            target = received[tick]
            checks = {
                'tick': target.tick == tick,
                'header': target.header == state.header,
                'speed': math.isclose(target.speed, expected_speed, rel_tol=0, abs_tol=1e-9),
                'emergency': not target.emergency,
                'source': target.source == 'stub',
            }
            report['responses'].append({
                'tick': target.tick, 'speed_mps': target.speed,
                'frame_id': target.header.frame_id,
                'stamp_sec': target.header.stamp.sec,
                'stamp_nanosec': target.header.stamp.nanosec,
                'emergency': target.emergency, 'source': target.source,
                'checks': checks,
            })
            failed = [name for name, passed in checks.items() if not passed]
            if failed:
                raise RuntimeError(f'tick {tick}: failed checks: {", ".join(failed)}')
            print(f'PASS tick={tick} speed={target.speed:g}m/s header/emergency/source OK')
        # Keep the subscription alive until all checks finish.
        del subscription
    finally:
        if executor is not None:
            executor.shutdown()
        if probe is not None:
            probe.destroy_node()
        if supervisor is not None:
            supervisor.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    args = parse_args()
    report = {
        'schema_version': 1,
        'check': 'stub_roundtrip',
        'observed_at_utc': datetime.now(timezone.utc).isoformat(),
        'status': 'failed',
        'configured_speed_mps': args.speed,
        'expected_speed_mps': args.speed if args.expected_speed is None else args.expected_speed,
        'responses': [],
        'scope': 'synthetic ROS roundtrip; not CARLA, perception, or vehicle safety validation',
    }
    try:
        check_roundtrip(args, report)
        report['status'] = 'passed'
    except (Exception, KeyboardInterrupt) as error:
        report['error'] = f'{type(error).__name__}: {error}'
        print(f'FAIL {report["error"]}', file=sys.stderr)
    if args.report is not None:
        try:
            args.report.parent.mkdir(parents=True, exist_ok=True)
            with args.report.open('x', encoding='utf-8') as stream:
                json.dump(report, stream, ensure_ascii=False, indent=2)
                stream.write('\n')
            print(f'Report: {args.report}')
        except OSError as error:
            print(f'FAIL could not create report (existing files are preserved): {error}',
                  file=sys.stderr)
            return 1
    return 0 if report['status'] == 'passed' else 1


if __name__ == '__main__':
    sys.exit(main())
