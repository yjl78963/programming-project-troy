#!/usr/bin/env python3
"""Read-only inventory for this repository's sensor bag contract; no accuracy claim."""
import argparse
from collections import Counter, defaultdict
from copy import deepcopy
import json
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace

from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message
import yaml
from check_bag_recompute import choose_bag
from pp_tracking.fusion_ros_adapter import camera_model, transform, xyz_points

EGO = '/ego/state'
IMAGE = '/ego/camera/front/image_raw'
INFO = '/ego/camera/front/camera_info'
LIDAR = '/ego/lidar/points'
DETECTIONS = '/perception/detections'
REQUIRED = {'/clock': 'rosgraph_msgs/msg/Clock', '/tf_static': 'tf2_msgs/msg/TFMessage',
    EGO: 'pp_msgs/msg/EgoState', IMAGE: 'sensor_msgs/msg/Image',
    INFO: 'sensor_msgs/msg/CameraInfo', LIDAR: 'sensor_msgs/msg/PointCloud2'}
DECODE = dict(REQUIRED, **{DETECTIONS: 'pp_msgs/msg/Detection2DArray'})


def ns(stamp):
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        raise ValueError('INVALID_STAMP')
    return stamp.sec*1_000_000_000+stamp.nanosec


class Inventory:
    def __init__(self, types, max_points):
        self.types, self.max_points = types, max_points
        self.counts, self.seen = Counter(), defaultdict(Counter)
        self.frames = defaultdict(set)
        self.ego, self.images, self.infos, self.clouds, self.detections = {}, {}, {}, {}, {}
        self.edges, self.errors, self.last_ego = {}, set(), None
        self.complete = True

    def take(self, topic, message):
        if topic == '/clock':
            self.seen[topic][ns(message.clock)] += 1
            return
        if topic == '/tf_static':
            for item in message.transforms:
                parent, child = item.header.frame_id, item.child_frame_id
                if not parent or not child or parent == child:
                    raise ValueError('INVALID_STATIC_TF_NAMES')
                pose = transform(child, parent, item.transform.translation, item.transform.rotation)
                key = parent, child
                if key in self.edges and self.edges[key] != pose:
                    raise ValueError('STATIC_TF_CHANGED')
                self.edges[key] = pose
            return
        stamp = ns(message.header.stamp)
        if stamp <= 0:
            raise ValueError('ZERO_SENSOR_OR_EGO_STAMP')
        self.seen[topic][stamp] += 1
        self.frames[topic].add(message.header.frame_id)
        if topic == EGO:
            key = message.tick, stamp
            if self.last_ego and (key[0] <= self.last_ego[0] or key[1] <= self.last_ego[1]):
                raise ValueError('EGO_DUPLICATE_OR_SESSION_REWIND')
            transform('base_link', 'map', message.pose.position, message.pose.orientation)
            if not all(math.isfinite(v) for v in (message.speed, message.accel, message.yaw_rate, message.route_s)):
                raise ValueError('INVALID_EGO_VALUES')
            self.ego[stamp], self.last_ego = message.tick, key
        elif topic == IMAGE:
            self.images[stamp] = SimpleNamespace(width=message.width, height=message.height,
                encoding=message.encoding, step=message.step, data=range(len(message.data)))
        elif topic == INFO:
            self.infos[stamp] = message
        elif topic == LIDAR:
            points = xyz_points(message, self.max_points)
            self.clouds[stamp] = (len(points), sum(all(math.isfinite(v) for v in p) for p in points))
        elif topic == DETECTIONS:
            self.detections[stamp] = (message.tick, len(message.detections))

    def report(self, origin):
        errors = set(self.errors)
        for topic, typename in REQUIRED.items():
            if self.types.get(topic) != typename or not self.counts[topic]:
                errors.add('MISSING_OR_WRONG_TYPE:'+topic)
        if DETECTIONS in self.types and self.types[DETECTIONS] != DECODE[DETECTIONS]:
            errors.add('WRONG_TYPE:'+DETECTIONS)
        expected_frames = {EGO: 'map', IMAGE: 'camera_front_optical',
                           INFO: 'camera_front_optical', LIDAR: 'lidar_top'}
        if DETECTIONS in self.types:
            expected_frames[DETECTIONS] = 'camera_front_optical'
        for topic, frame in expected_frames.items():
            if self.frames[topic] != {frame}:
                errors.add('FRAME_MISMATCH:'+topic)
        stamps = set(self.ego)
        missing = {}
        for topic in ('/clock', IMAGE, INFO, LIDAR):
            absent = sorted(stamps-set(self.seen[topic]))
            extra = set(self.seen[topic])-stamps
            missing[topic] = dict(count=len(absent), first_stamps_ns=absent[:10])
            if absent or extra:
                errors.add('STAMP_SET_MISMATCH:'+topic)
            if any(n != 1 for s, n in self.seen[topic].items() if s in stamps):
                errors.add('DUPLICATE_SAMPLES:'+topic)
        for stamp in set(self.images) & set(self.infos):
            try:
                camera = camera_model(self.infos[stamp], self.images[stamp])
                if (not all(math.isfinite(v) for v in (camera.fx, camera.fy, camera.cx, camera.cy))
                        or min(camera.fx, camera.fy) <= 0 or min(camera.width, camera.height) <= 0
                        or len(camera.distortion) not in (4, 5, 8)
                        or any(not math.isfinite(v) or v != 0 for v in camera.distortion)):
                    raise ValueError('UNSUPPORTED_CAMERA_FOR_CURRENT_FUSION')
            except Exception as error:
                errors.add('CAMERA:'+str(error))
        for stamp, (tick, _) in self.detections.items():
            if self.ego.get(stamp) != tick:
                errors.add('DETECTION_TICK_STAMP_MISMATCH')
        if DETECTIONS in self.types and set(self.detections) != stamps:
            errors.add('DETECTION_SAMPLES_MISSING_OR_EXTRA')
        if any(n != 1 for n in self.seen[DETECTIONS].values()):
            errors.add('DUPLICATE_SAMPLES:'+DETECTIONS)
        graph = defaultdict(set)
        parents = {}
        for parent, child in self.edges:
            if child in parents and parents[child] != parent:
                errors.add('MULTIPLE_STATIC_TF_PARENTS:'+child)
            parents[child] = parent
            graph[parent].add(child)
            graph[child].add(parent)
        for child in parents:
            visited, frame = set(), child
            while frame in parents:
                if frame in visited:
                    errors.add('STATIC_TF_CYCLE')
                    break
                visited.add(frame)
                frame = parents[frame]
        reachable, pending = set(), ['base_link']
        while pending:
            frame = pending.pop()
            if frame not in reachable:
                reachable.add(frame)
                pending.extend(graph[frame]-reachable)
        if not {'lidar_top', 'camera_front_optical'} <= reachable:
            errors.add('STATIC_TF_CHAIN_MISSING')
        if not stamps:
            errors.add('NO_VALID_EGO_FRAMES')
        if not self.complete:
            errors.add('SCAN_LIMIT_REACHED')
        return dict(status='structural_pass' if not errors else 'needs_attention',
            origin=origin, real_sensor_accuracy_verified=False, operational_readiness='not_evaluated',
            complete_scan=self.complete, ego_ticks=len(stamps), issues=sorted(errors),
            counts=dict(self.counts), topic_types=self.types, frames={t: sorted(v) for t, v in self.frames.items()},
            missing_for_ego=missing, empty_cloud_messages=sum(n == 0 for n, _ in self.clouds.values()),
            clouds_without_finite_xyz=sum(n > 0 and valid == 0 for n, valid in self.clouds.values()),
            detections=dict(topic_present=DETECTIONS in self.types, received=len(self.detections),
                empty_arrays=sum(n == 0 for _, n in self.detections.values()),
                missing_for_ego=len(stamps-set(self.detections))),
            static_tf_edges=[list(edge) for edge in sorted(self.edges)],
            evaluation_gt_topic_present='/sim/gt/actors' in self.types,
            evaluation_gt_messages=self.counts['/sim/gt/actors'],
            optional_pipeline_topics={t: self.counts[t] for t in ('/map/route', '/map/zones', '/map/static_obstacles')})


def scan(bag, max_messages, max_points):
    metadata = yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    for name in metadata['relative_file_paths']:
        path = (bag/name).resolve()
        if not path.is_relative_to(bag) or not path.is_file():
            raise ValueError('MISSING_OR_OUTSIDE_BAG_FILE:'+name)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=metadata['storage_identifier']),
                rosbag2_py.ConverterOptions('', ''))
    inventory = Inventory({t.name: t.type for t in reader.get_all_topics_and_types()}, max_points)
    processed = 0
    while reader.has_next():
        if processed >= max_messages or len(inventory.ego) >= 5000:
            inventory.complete = False
            break
        topic, raw, _ = reader.read_next()
        inventory.counts[topic] += 1
        processed += 1
        if topic not in DECODE or inventory.types[topic] != DECODE[topic]:
            continue
        try:
            inventory.take(topic, deserialize_message(raw, get_message(DECODE[topic])))
        except Exception as error:
            inventory.errors.add(topic+':'+type(error).__name__+':'+str(error))
    origin = 'unverified'
    sidecar = bag.parent/'summary.json'
    if sidecar.is_file():
        declared = json.loads(sidecar.read_text())
        if declared.get('scope') == 'Synthetic recording and recorded-message replay only':
            origin = 'synthetic_declared_by_sidecar'
    return inventory, origin


def check_tool(inventory, origin):
    if inventory.report(origin)['status'] != 'structural_pass':
        raise ValueError('Self-check requires a structurally passing bag')
    for name in ('clock_missing', 'image_missing', 'wrong_frame', 'invalid_tf', 'bad_calibration'):
        changed = deepcopy(inventory)
        if name == 'clock_missing':
            changed.counts['/clock'] = 0
            changed.seen['/clock'].clear()
        elif name == 'image_missing':
            stamp = next(iter(changed.images))
            changed.images.pop(stamp)
            changed.seen[IMAGE].pop(stamp)
        elif name == 'wrong_frame':
            changed.frames[LIDAR] = {'wrong_frame'}
        elif name == 'invalid_tf':
            changed.edges.clear()
        else:
            next(iter(changed.infos.values())).k[0] = 0.0
        if changed.report(origin)['status'] != 'needs_attention':
            raise AssertionError('Bad input was accepted: '+name)
        print('PASS rejects_'+name, flush=True)
    print('BAG_AUDIT_TOOL_CHECK_PASS', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag', type=Path)
    parser.add_argument('--self-check', action='store_true')
    parser.add_argument('--notes-root', type=Path, default=Path.home()/'pp_notes/day8')
    parser.add_argument('--source-notes', type=Path, default=Path.home()/'pp_notes/day7')
    parser.add_argument('--max-messages', type=int, default=200000)
    args = parser.parse_args()
    args.notes_root.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='bag_input_audit_', dir=args.notes_root))
    report = dict(status='read_error', real_sensor_accuracy_verified=False)
    try:
        if args.max_messages < 1:
            raise ValueError('max-messages must be positive')
        bag = args.bag.expanduser().resolve() if args.bag else choose_bag(args.source_notes, None)
        print('SOURCE_BAG='+str(bag), flush=True)
        config = Path(__file__).resolve().parents[1]/'src/pp_bringup/config/fusion_tracker.yaml'
        maximum = yaml.safe_load(config.read_text())['fusion_tracker']['ros__parameters']['max_points']
        inventory, origin = scan(bag, args.max_messages, maximum)
        report = inventory.report(origin)
        report['source_bag'], report['current_fusion_max_points'] = str(bag), maximum
        if args.self_check:
            check_tool(inventory, origin)
        print('DATA_ORIGIN='+origin, flush=True)
        print('EGO_TICKS='+str(report['ego_ticks']), flush=True)
        print('REAL_SENSOR_ACCURACY=NOT_EVALUATED', flush=True)
        for issue in report['issues']:
            print('CHECK: '+issue, flush=True)
    except Exception:
        import traceback
        report.update(status='read_error', traceback=traceback.format_exc())
        print(report['traceback'], flush=True)
    (out/'report.json').write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    lines = ['# 센서 bag 인수 점검', '', '상태: '+report['status'],
             '이 검사는 현재 코드의 입력 형식 점검이며 실제 정확도·운용 준비 판정이 아니다.', '']
    if 'counts' in report:
        lines += ['출처 표시: '+report['origin'], '유효 Ego 틱: '+str(report['ego_ticks']),
                  '실제 센서 정확도: 미평가', '',
                  '빈 점군 메시지: '+str(report['empty_cloud_messages']),
                  '빈 검출 배열: '+str(report['detections']['empty_arrays']),
                  'Ego 대비 검출 미수신: '+str(report['detections']['missing_for_ego']), '',
                  '| Ego 시각에 필요한 자료 | 미수신 수 |', '|---|---:|']
        lines += [f'| {t} | {v["count"]} |' for t, v in report['missing_for_ego'].items()]
        lines += ['', '| 토픽 | 관측 좌표계 |', '|---|---|']
        lines += [f'| {t} | {", ".join(frames)} |' for t, frames in sorted(report['frames'].items())]
        lines += ['']
        lines += ['| 토픽 | 메시지 수 |', '|---|---:|']
        lines += [f'| {t} | {n} |' for t, n in sorted(report['counts'].items())]
        lines += ['', '확인 사항:']+[('- '+s) for s in report['issues']]
    (out/'report.md').write_text('\n'.join(lines)+'\n')
    marker = {'structural_pass': 'BAG_INPUT_AUDIT_PASS', 'needs_attention': 'BAG_INPUT_AUDIT_NEEDS_ATTENTION'}
    print('RESULT_DIR='+str(out), flush=True)
    print(marker.get(report['status'], 'BAG_INPUT_AUDIT_ERROR'), flush=True)
    return 0 if report['status'] == 'structural_pass' else 1


if __name__ == '__main__':
    raise SystemExit(main())
