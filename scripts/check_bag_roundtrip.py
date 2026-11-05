#!/usr/bin/env python3
"""Record a synthetic ROS chain, inspect the bag, then replay recorded messages only."""
import argparse
from collections import Counter
from copy import deepcopy
import gc
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile
import time
import traceback

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.serialization import serialize_message, deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message
import yaml
from check_pipeline_ros import Harness, require


TOPICS = {
    '/clock': 'rosgraph_msgs/msg/Clock',
    '/tf_static': 'tf2_msgs/msg/TFMessage',
    '/ego/state': 'pp_msgs/msg/EgoState',
    '/ego/camera/front/image_raw': 'sensor_msgs/msg/Image',
    '/ego/camera/front/camera_info': 'sensor_msgs/msg/CameraInfo',
    '/ego/lidar/points': 'sensor_msgs/msg/PointCloud2',
    '/perception/detections': 'pp_msgs/msg/Detection2DArray',
    '/map/zones': 'pp_msgs/msg/ZoneMap',
    '/map/route': 'nav_msgs/msg/Path',
    '/map/static_obstacles': 'pp_msgs/msg/ObstacleArray',
    '/perception/objects': 'pp_msgs/msg/ObjectArray',
    '/perception/fusion_status': 'diagnostic_msgs/msg/DiagnosticArray',
    '/system/health': 'pp_msgs/msg/SensorHealth',
    '/planning/zone_info': 'pp_msgs/msg/ZoneInfo',
    '/planning/risk': 'pp_msgs/msg/RiskState',
    '/planning/speed_requests': 'pp_msgs/msg/SpeedRequest',
    '/control/target_speed': 'pp_msgs/msg/TargetSpeed',
    '/system/mode': 'pp_msgs/msg/DrivingMode',
    '/system/reset': 'std_msgs/msg/Empty',
}
LATCHED = {'/tf_static', '/map/zones', '/map/route', '/map/static_obstacles'}
SENSORS = {t for t in TOPICS if t.startswith('/ego/camera/') or t == '/ego/lidar/points'}


def qos(topic, replay=False):
    return QoSProfile(depth=200,
        reliability=(ReliabilityPolicy.BEST_EFFORT if topic in SENSORS and not replay
                     else ReliabilityPolicy.RELIABLE),
        durability=(DurabilityPolicy.TRANSIENT_LOCAL if topic in LATCHED
                    else DurabilityPolicy.VOLATILE))


def digest(topic, message):
    # CDR alignment padding is not message data and can change on reserialization.
    result = hashlib.sha256()
    def feed(value):
        if hasattr(value, 'get_fields_and_field_types'):
            for field in value.get_fields_and_field_types():
                feed(getattr(value, field))
        elif isinstance(value, (bytes, bytearray)) or hasattr(value, 'tobytes'):
            raw = bytes(value) if isinstance(value, (bytes, bytearray)) else value.tobytes()
            result.update(b'B'+str(len(raw)).encode()+b':'+raw)
        elif isinstance(value, (list, tuple)):
            result.update(b'L'+str(len(value)).encode()+b':')
            for item in value:
                feed(item)
        else:
            result.update(json.dumps(value, ensure_ascii=True).encode()+b'\0')
    feed(message)
    return topic, result.hexdigest()


class Capture:
    def __init__(self, *, bag=None, replay=False):
        self.node = rclpy.create_node('bag_roundtrip_capture')
        self.counts, self.fingerprints = Counter(), Counter()
        self.writer = None
        if bag is not None:
            self.writer = rosbag2_py.SequentialWriter()
            self.writer.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'),
                             rosbag2_py.ConverterOptions('', ''))
        for topic, typename in TOPICS.items():
            if self.writer is not None:
                self.writer.create_topic(rosbag2_py.TopicMetadata(
                    name=topic, type=typename, serialization_format='cdr'))
            self.node.create_subscription(get_message(typename), topic,
                lambda message, name=topic: self.receive(name, message), qos(topic, replay))

    def receive(self, topic, message):
        raw = serialize_message(message)
        if self.writer is not None:
            self.writer.write(topic, raw, time.time_ns())
        self.counts[topic] += 1
        self.fingerprints[digest(topic, message)] += 1

    def close(self):
        self.node.destroy_node()
        self.writer = None
        gc.collect()


def read_bag(bag):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    require(types == TOPICS, 'Bag topic/type definitions differ')
    rows, fingerprints = [], Counter()
    while reader.has_next():
        topic, raw, receipt_ns = reader.read_next()
        message = deserialize_message(raw, get_message(types[topic]))
        rows.append((topic, message, receipt_ns))
        fingerprints[digest(topic, message)] += 1
    return rows, fingerprints


def validate(rows):
    grouped = {topic: [] for topic in TOPICS}
    for topic, message, _ in rows:
        grouped[topic].append(message)
    require(all(grouped.values()), 'At least one required topic has no messages')
    ego = {m.tick: m for m in grouped['/ego/state']}
    require(len(grouped['/ego/state']) == 21 and set(ego) == set(range(1, 22)),
            'Ego ticks are incomplete or duplicated')
    for topic in ('/perception/detections', '/system/health', '/planning/zone_info'):
        require(len(grouped[topic]) == 21 and {m.tick for m in grouped[topic]} == set(ego),
                'Per-tick output incomplete: '+topic)
    for topic in ('/perception/detections', '/perception/objects', '/system/health',
                  '/planning/zone_info', '/planning/risk', '/planning/speed_requests',
                  '/control/target_speed', '/system/mode'):
        for message in grouped[topic]:
            reference = ego.get(message.tick)
            require(reference is not None and message.header.stamp == reference.header.stamp,
                    'Tick/stamp mismatch: '+topic)
            expected_frame = ('camera_front_optical' if topic == '/perception/detections' else 'map')
            require(message.header.frame_id == expected_frame, 'Frame mismatch: '+topic)
    def stamp(m):
        return m.sec*1_000_000_000+m.nanosec
    stamps = {stamp(m.header.stamp) for m in ego.values()}
    require(len(grouped['/clock']) == 21 and {stamp(m.clock) for m in grouped['/clock']} == stamps,
            'Clock samples differ')
    for topic, frame in (('/ego/camera/front/image_raw', 'camera_front_optical'),
                         ('/ego/camera/front/camera_info', 'camera_front_optical'),
                         ('/ego/lidar/points', 'lidar_top')):
        require(len(grouped[topic]) == 21 and {stamp(m.header.stamp) for m in grouped[topic]} == stamps,
                'Missing raw sensor samples: '+topic)
        require(all(m.header.frame_id == frame for m in grouped[topic]), 'Sensor frame mismatch')
    targets = {m.tick: m for m in grouped['/control/target_speed']}
    require(set(targets) == set(ego), 'Missing target speed tick')
    require(targets[1].speed == 0.0 and targets[1].emergency, 'First unknown velocity became normal')
    require(all(targets[t].speed == 0.0 for t in range(1, 20)), 'Yield/stop released too early')
    require(all(targets[t].speed == 12.0 and not targets[t].emergency for t in (20, 21)),
            'Positive clearance did not restore normal speed')
    require(not targets[9].emergency, 'Accepted reset bypassed next-tick behavior')
    objects = {m.tick: m for m in grouped['/perception/objects']}
    require(set(objects) == set(range(2, 22)), 'Unknown first observation was emitted or an output was lost')
    ids = {m.objects[0].track_id for t, m in objects.items() if 2 <= t <= 20 and len(m.objects) == 1}
    require(len(ids) == 1 and all(len(objects[t].objects) == 1 for t in range(2, 21)),
            'Track continuity missing')
    require(not objects[21].objects, 'Final successful empty result missing')
    risks = {m.tick: m for m in grouped['/planning/risk']}
    require(set(risks) == set(range(2, 22)), 'Risk input completeness differs')
    require(all(risks[t].decision == risks[t].PEDESTRIAN_YIELD for t in range(2, 20)),
            'Pedestrian yield sequence missing')
    require(risks[20].decision == risks[20].FREE, 'Positive clearance not recorded')
    require(len(grouped['/system/reset']) == 2, 'Reset command record incomplete')
    reasons = [m.reason for m in grouped['/system/mode']]
    require(any('RESET_REJECTED:NOT_STOPPED' in r for r in reasons)
            and any('RESET_ACCEPTED_WAIT_NEXT_TICK' in r for r in reasons), 'Reset outcomes missing')
    return dict(ticks=len(ego), topics=len(grouped), messages=len(rows), track_ids=sorted(ids))


def record(bag):
    harness = Harness()
    capture = None
    try:
        capture = Capture(bag=bag)
        harness.executor.add_node(capture.node)
        required_counts = dict(ego=6, clock=6, image=3, info=2, points=3, detections=2)
        publishers = ((harness.node.pub, 3), (harness.node.status_pub, 2),
            (harness.monitor.pub, 4), (harness.zone.info_pub, 3), (harness.zone.pub, 3),
            (harness.risk.request_pub, 3), (harness.risk.state_pub, 2),
            (harness.supervisor.target_pub, 2), (harness.supervisor.mode_pub, 2),
            (harness.reset_pub, 2))
        harness.spin(lambda: all(capture.counts[t] for t in LATCHED)
                     and all(p.get_subscription_count() >= required_counts[key]
                             for key, p in harness.pubs.items())
                     and all(p.get_subscription_count() >= n for p, n in publishers), 5.0)
        harness.cold_start_and_reset()
        for tick in range(10, 21):
            target = harness.frame(tick, lateral=0.2*(tick-9))
            require(target.speed == (12.0 if tick == 20 else 0.0), 'Unexpected live target')
        require(harness.frame(21, empty=True).speed == 12.0, 'Final empty frame failed')
        harness.flush(0.2)
        return capture.fingerprints.copy()
    finally:
        if capture is not None:
            harness.executor.remove_node(capture.node)
            capture.close()
        harness.close()


def replay(bag, out, expected):
    overrides = {t: dict(history='keep_last', depth=200, reliability='reliable',
        durability='transient_local' if t in LATCHED else 'volatile') for t in TOPICS}
    config = out/'replay_qos.yaml'
    config.write_text(yaml.safe_dump(overrides))
    rclpy.init(args=[])
    capture = Capture(replay=True)
    executor = SingleThreadedExecutor()
    executor.add_node(capture.node)
    process = None
    try:
        require(not any(capture.node.count_publishers(t) for t in TOPICS),
                'Other publishers remain: stop old test/production nodes')
        with (out/'playback.log').open('w') as log:
            process = subprocess.Popen(['ros2', 'bag', 'play', str(bag), '--delay', '2',
                '--disable-keyboard-controls', '--wait-for-all-acked', '2000',
                '--qos-profile-overrides-path', str(config)], stdout=log, stderr=subprocess.STDOUT)
            end = time.monotonic()+60
            while process.poll() is None and time.monotonic() < end:
                executor.spin_once(timeout_sec=0.01)
            require(process.poll() is not None, 'Playback exceeded 60 seconds')
            require(process.returncode == 0, 'ros2 bag play failed: see playback.log')
            end = time.monotonic()+1
            while time.monotonic() < end:
                executor.spin_once(timeout_sec=0.01)
        require(capture.fingerprints == expected,
                'Replay content/count differs: missing='+str(sum((expected-capture.fingerprints).values()))
                +', extra='+str(sum((capture.fingerprints-expected).values())))
        return dict(capture.counts)
    finally:
        if process is not None and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        executor.remove_node(capture.node)
        executor.shutdown()
        capture.close()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root', type=Path, default=Path.home()/'pp_notes/day7')
    args = parser.parse_args()
    args.output_root.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='bag_roundtrip_', dir=args.output_root))
    report = dict(status='failed', scope='Synthetic recording and recorded-message replay only',
                  inference_rerun=False, real_sensor_accuracy_verified=False)
    try:
        bag = out/'synthetic_chain'
        expected = record(bag)
        require((bag/'metadata.yaml').is_file(), 'Bag metadata not finalized')
        rows, stored = read_bag(bag)
        require(stored == expected, 'Disk data differs from recorder receipt')
        report['recording'] = validate(rows)
        print('PASS bag_record_and_offline_check', flush=True)
        for label, topic in (('missing_clock', '/clock'), ('missing_targets', '/control/target_speed')):
            try:
                validate([r for r in rows if r[0] != topic])
            except RuntimeError:
                print('PASS rejects_'+label, flush=True)
            else:
                raise RuntimeError('Incomplete bag was accepted: '+label)
        broken = deepcopy(rows)
        next(m for t, m, _ in broken if t == '/perception/objects').header.stamp.nanosec += 1
        try:
            validate(broken)
        except RuntimeError:
            print('PASS rejects_wrong_stamp', flush=True)
        else:
            raise RuntimeError('Wrong timestamp was accepted')
        report['replayed_counts'] = replay(bag, out, expected)
        print('PASS replay_message_integrity', flush=True)
        root = Path(__file__).resolve().parents[1]
        tracked = sorted(p for folder in ('src', 'scripts') for p in (root/folder).rglob('*')
                         if p.is_file() and p.suffix in ('.py', '.yaml', '.msg', '.xml', '.cfg'))
        manifest = {str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest() for p in tracked}
        (out/'source_hashes.json').write_text(json.dumps(manifest, indent=2)+'\n')
        report.update(status='passed', bag=str(bag), storage='sqlite3',
                      receipt_time='Recorder wall-clock receipt; not sensor latency',
                      context='Synthetic flat ground, confirmed feet, rule=False, road=(2m,0m)')
    except Exception:
        report['traceback'] = traceback.format_exc()
        print(report['traceback'], flush=True)
    (out/'summary.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    print('RESULT_DIR='+str(out), flush=True)
    print('BAG_ROUNDTRIP_CHECK_PASS' if report['status'] == 'passed' else 'BAG_ROUNDTRIP_CHECK_FAIL', flush=True)
    return 0 if report['status'] == 'passed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
