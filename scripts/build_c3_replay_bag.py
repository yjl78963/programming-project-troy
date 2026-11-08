#!/usr/bin/env python3
"""D50: join source sensors and a verified D49 cache into one offline MCAP."""
import argparse
from collections import Counter
import csv
import hashlib
from html import escape
import json
from pathlib import Path
import shutil
import tempfile

import build_c3_detection_cache as D

C = D.C
ROOT = Path(__file__).resolve().parents[1]
require = D.require
TYPES = {
    '/clock': 'rosgraph_msgs/msg/Clock',
    C.EGO: 'pp_msgs/msg/EgoState',
    C.IMAGE: 'sensor_msgs/msg/Image',
    '/ego/camera/front/camera_info': 'sensor_msgs/msg/CameraInfo',
    '/ego/lidar/points': 'sensor_msgs/msg/PointCloud2',
    '/tf': 'tf2_msgs/msg/TFMessage',
    '/tf_static': 'tf2_msgs/msg/TFMessage',
    '/map/route': 'nav_msgs/msg/Path',
    '/map/zones': 'pp_msgs/msg/ZoneMap',
    '/map/static_obstacles': 'pp_msgs/msg/ObstacleArray',
}
STATIC = {'/tf_static', '/map/route', '/map/zones', '/map/static_obstacles'}
RUNNER_SHA = '4d93f2b0f5c933fa7db65a1f22834d9327ec17052108b212e1fa884332004be0'


def passed_proof(path):
    if path is None:
        choices = []
        for candidate in (Path.home() / 'pp_notes/day49').glob('c3_detection_cache_*/summary.json'):
            try:
                if candidate.stat().st_size < 2_000_000:
                    value = json.loads(candidate.read_text())
                    if value.get('status') == 'passed':
                        choices.append(candidate)
            except (OSError, ValueError):
                continue
        require(bool(choices), 'D49_PASSED_PROOF_MISSING')
        path = max(choices, key=lambda p: p.stat().st_mtime_ns)
    path = Path(path).expanduser().resolve()
    report = json.loads(path.read_text())
    require(report.get('status') == 'passed' and report.get('full_source_detection_inference') is True
            and report.get('source_and_original_config_unchanged') is True, 'D49_NOT_PASSED')
    n = report['source_frames']
    require(type(n) is int and 1 <= n <= 5000
            and all(report[k] == n for k in ('processed_frames', 'detection_messages', 'readback_messages')),
            'D49_COVERAGE_INCOMPLETE')
    require(report['model_sha256'] == C.C3_SHA and report['output_topics'] == [D.DET]
            and report['trial_config']['device'] == 'cpu' and report['trial_config']['half'] is False
            and report['trial_config']['conf'] == .6, 'D49_MODEL_OR_CONFIG_CHANGED')
    require(report['runner_sha256'] == RUNNER_SHA == C.sha(ROOT / 'scripts/build_c3_detection_cache.py')
            and report['D48_checker_sha256'] == C.sha(ROOT / 'scripts/check_c3_cpu_sample.py')
            and report['postprocess_source_sha256'] == C.sha(ROOT / 'src/pp_detection/pp_detection/yolo_detector.py'),
            'D49_SOURCE_CHANGED')
    return path, report


def cache_inputs(proof_path, report):
    cache = Path(report['output_bag']).expanduser().resolve()
    require(cache == proof_path.parent / 'detections_bag', 'D49_CACHE_PATH_MISMATCH')
    manifest = cache / 'c3_cache_provenance.json'
    require(json.loads(manifest.read_text()) == report, 'D49_PROVENANCE_MISMATCH')
    files = report['output_file_sha256']
    require('metadata.yaml' in files and any(p.endswith('.mcap') for p in files), 'CACHE_FILES_MISSING')
    import yaml
    meta = yaml.safe_load((cache / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    require(meta['storage_identifier'] == 'mcap'
            and set(files) == {'metadata.yaml', *meta['relative_file_paths']}, 'CACHE_FILE_SET_CHANGED')
    for name, digest in files.items():
        p = (cache / name).resolve()
        require(p.is_relative_to(cache) and p.is_file() and C.sha(p) == digest, 'CACHE_BYTES_CHANGED:' + name)
    rows_path = proof_path.parent / 'frames.csv'
    with rows_path.open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    for row in rows:
        for key in ('image_index', 'tick', 'stamp_ns', 'source_log_time_ns', 'kept_person_boxes'):
            row[key] = int(row[key])
    require(len(rows) == report['source_frames'] and [r['image_index'] for r in rows] == list(range(len(rows)))
            and len({r['stamp_ns'] for r in rows}) == len(rows), 'D49_FRAME_TABLE_INVALID')
    D.readback(cache, rows)
    require(sum(r['kept_person_boxes'] == 0 for r in rows) == report['empty_detection_messages']
            and sum(r['kept_person_boxes'] for r in rows) == report['detection_boxes']
            and sum(r['kept_person_boxes'] > 0 for r in rows) == report['frames_with_detections'],
            'D49_DETECTION_COUNTS_CHANGED')
    watched = {str(proof_path): C.sha(proof_path), str(manifest): C.sha(manifest), str(rows_path): C.sha(rows_path)}
    watched.update({str(cache / name): digest for name, digest in files.items()})
    return cache, rows, watched


def topic_metadata(reader):
    topics = {t.name: t for t in reader.get_all_topics_and_types()}
    require(all(name in topics and topics[name].type == kind for name, kind in TYPES.items()),
            'SOURCE_TOPIC_MISSING_OR_WRONG_TYPE')
    require(D.DET not in topics, 'SOURCE_ALREADY_CONTAINS_DETECTIONS')
    return topics


def digest_record(digest, timestamp, raw):
    # Per-topic ordered stream: original log timestamp + exact serialized CDR.
    digest.update(int(timestamp).to_bytes(8, 'big', signed=True))
    digest.update(len(raw).to_bytes(8, 'big'))
    digest.update(raw)


def verify_output(output, expected_counts, expected_digests, expected_qos):
    reader = C.reader(output, [*TYPES, D.DET])
    topics = {t.name: t for t in reader.get_all_topics_and_types()}
    require({n: t.type for n, t in topics.items()} == {**TYPES, D.DET: 'pp_msgs/msg/Detection2DArray'},
            'REPLAY_TOPIC_SET_CHANGED')
    require({n: t.offered_qos_profiles for n, t in topics.items()} == expected_qos, 'REPLAY_QOS_CHANGED')
    counts = Counter()
    digests = {name: hashlib.sha256() for name in topics}
    last = None
    while reader.has_next():
        name, raw, timestamp = reader.read_next()
        require(last is None or timestamp >= last, 'REPLAY_LOG_TIME_REVERSED')
        last = timestamp
        counts[name] += 1
        digest_record(digests[name], timestamp, raw)
    require(dict(counts) == expected_counts, 'REPLAY_MESSAGE_COUNT_CHANGED')
    require({k: v.hexdigest() for k, v in digests.items()} == expected_digests, 'REPLAY_CDR_OR_TIMESTAMP_CHANGED')
    del reader
    return dict(counts)


def run(args, out):
    from rclpy.serialization import deserialize_message
    from pp_msgs.msg import EgoState, Detection2DArray
    from sensor_msgs.msg import Image, CameraInfo, PointCloud2
    from rosgraph_msgs.msg import Clock
    import rosbag2_py
    import yaml

    proof_path, report = passed_proof(args.proof)
    cache, rows, watched = cache_inputs(proof_path, report)
    proof48_path = Path(report['D48_proof']).expanduser().resolve()
    require(C.sha(proof48_path) == report['D48_proof_sha256'], 'D48_PROOF_BYTES_CHANGED')
    proof48 = json.loads(proof48_path.read_text())
    require(proof48['status'] == 'passed' and proof48['trial_config'] == report['trial_config']
            and report['source_input_sha256'] == proof48['source_input_sha256'], 'D48_CHAIN_MISMATCH')
    config = ROOT / 'src/pp_bringup/config/detection.yaml'
    require(C.sha(config) == proof48['original_config_sha256'], 'ORIGINAL_CONFIG_CHANGED')
    watched.update({str(proof48_path): C.sha(proof48_path), str(config): C.sha(config)})
    bag, n, source_files = C.bag_inputs(Path(report['source_bag']))
    print('C3_REPLAY_STAGE=hashing_inputs', flush=True)
    source_hashes = {str(p): C.sha(p) for p in source_files}
    require(n == len(rows) and source_hashes == report['source_input_sha256'], 'SOURCE_CHANGED_SINCE_D49')
    watched.update(source_hashes)
    need_bytes = sum(p.stat().st_size for p in source_files) + sum(p.stat().st_size for p in cache.glob('*.mcap')) + 64 * 1024**2
    require(shutil.disk_usage(out).free >= need_bytes, 'INSUFFICIENT_DISK_FOR_REPLAY_BAG')

    frames = {r['stamp_ns']: r for r in rows}
    reader = C.reader(bag, [C.EGO])
    index = 0
    while reader.has_next():
        _, raw, _ = reader.read_next()
        msg = deserialize_message(raw, EgoState)
        require(index < n and msg.tick == rows[index]['tick'] and C.stamp(msg) == rows[index]['stamp_ns']
                and msg.header.frame_id == 'map', 'SOURCE_EGO_ALIGNMENT_CHANGED')
        if index:
            require(msg.tick == rows[index-1]['tick'] + 1 and C.stamp(msg) > rows[index-1]['stamp_ns'], 'SOURCE_EGO_GAP')
        index += 1
    require(index == n, 'SOURCE_EGO_COUNT_CHANGED')
    del reader
    detections = {}
    reader = C.reader(cache, [D.DET])
    while reader.has_next():
        _, raw, timestamp = reader.read_next()
        msg = deserialize_message(raw, Detection2DArray)
        detections[C.stamp(msg)] = (raw, timestamp)
    del reader

    reader = C.reader(bag, list(TYPES))
    topics = topic_metadata(reader)
    meta = yaml.safe_load((bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    counts_from_metadata = {t['topic_metadata']['name']: t['message_count'] for t in meta['topics_with_message_count']}
    require(counts_from_metadata.get('/sim/fault', 0) == 0, 'FAULT_RECORDING_NEEDS_SEPARATE_REPLAY_POLICY')
    expected_counts = {name: (1 if name in STATIC else n) for name in TYPES}
    require(all(counts_from_metadata.get(name) == count for name, count in expected_counts.items()), 'SOURCE_COVERAGE_INCOMPLETE')
    output = out / 'replay_bag'
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(output), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    for name in TYPES:
        writer.create_topic(topics[name])
    det_meta = rosbag2_py.TopicMetadata(name=D.DET, type='pp_msgs/msg/Detection2DArray', serialization_format='cdr',
                                       offered_qos_profiles=topics[C.EGO].offered_qos_profiles)
    writer.create_topic(det_meta)
    qos = {name: topics[name].offered_qos_profiles for name in TYPES}
    qos[D.DET] = det_meta.offered_qos_profiles
    counts = Counter()
    digests = {name: hashlib.sha256() for name in [*TYPES, D.DET]}
    seen = {name: set() for name in (C.IMAGE, '/ego/camera/front/camera_info', '/ego/lidar/points', '/clock')}
    previous_time = None
    kinds = {C.IMAGE: Image, '/ego/camera/front/camera_info': CameraInfo, '/ego/lidar/points': PointCloud2, '/clock': Clock}

    def write(name, raw, timestamp):
        writer.write(name, raw, timestamp)
        counts[name] += 1
        digest_record(digests[name], timestamp, raw)

    print('C3_REPLAY_STAGE=joining_without_inference', flush=True)
    while reader.has_next():
        name, raw, timestamp = reader.read_next()
        require(previous_time is None or timestamp >= previous_time, 'SOURCE_LOG_TIME_REVERSED')
        previous_time = timestamp
        if name in kinds:
            msg = deserialize_message(raw, kinds[name])
            if name == '/clock':
                require(msg.clock.sec >= 0 and 0 <= msg.clock.nanosec < 10**9, 'INVALID_SOURCE_CLOCK')
            stamp = (msg.clock.sec * 10**9 + msg.clock.nanosec) if name == '/clock' else C.stamp(msg)
            require(stamp in frames and stamp not in seen[name], 'SOURCE_SENSOR_DUPLICATE_OR_UNALIGNED:' + name)
            seen[name].add(stamp)
            row = frames[stamp]
            if name == C.IMAGE:
                require(row['image_index'] == counts[C.IMAGE] and row['source_log_time_ns'] == timestamp
                        and hashlib.sha256(bytes(msg.data)).hexdigest() == row['image_sha256']
                        and msg.header.frame_id == 'camera_front_optical', 'SOURCE_IMAGE_CHANGED_SINCE_D49')
        write(name, raw, timestamp)
        if name == C.IMAGE:
            det_raw, det_time = detections.pop(stamp)
            require(det_time == timestamp, 'CACHE_IMAGE_LOG_TIME_MISMATCH')
            write(D.DET, det_raw, det_time)
            if counts[C.IMAGE] == 1 or counts[C.IMAGE] % 50 == 0 or counts[C.IMAGE] == n:
                print('C3_REPLAY_PROGRESS=' + str(counts[C.IMAGE]) + '/' + str(n), flush=True)
    del reader
    del writer
    expected_counts[D.DET] = n
    require(dict(counts) == expected_counts and not detections and all(len(v) == n for v in seen.values()), 'REPLAY_JOIN_INCOMPLETE')
    digests = {k: v.hexdigest() for k, v in digests.items()}
    print('C3_REPLAY_STAGE=readback_and_source_check', flush=True)
    readback = verify_output(output, expected_counts, digests, qos)
    require(all(C.sha(Path(p)) == digest for p, digest in watched.items()), 'INPUT_CHANGED_DURING_JOIN')
    output_hashes = {p.name: C.sha(p) for p in output.iterdir() if p.is_file()}
    result = dict(status='passed',source_frames=n,aligned_detection_frames=n,source_bag=str(bag),D49_proof=str(proof_path),
                  input_sha256=watched,output_bag=str(output),output_file_sha256=output_hashes,topic_counts=expected_counts,
                  readback_topic_counts=readback,topic_stream_sha256=digests,source_qos_preserved=True,
                  detection_qos_source=C.EGO,exact_CDR_and_log_timestamps_preserved=True,
                  empty_detection_messages=report['empty_detection_messages'],detection_boxes=report['detection_boxes'],
                  excluded_source_topics={k:v for k,v in counts_from_metadata.items() if k not in TYPES},
                  GT_read=False,GT_copied=False,inference_run=False,ROS_nodes_started=False,ROS_bag_play_started=False,
                  DDS_delivery_validated=False,Fusion_Risk_control_validated=False,whole_pipeline_20hz_validated=False,
                  CARLA_closed_loop_run=False,runner_sha256=C.sha(Path(__file__)))
    (output / 'c3_replay_provenance.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--proof', type=Path)
    parser.add_argument('--output-root', type=Path, default=Path.home() / 'pp_notes/day50')
    args = parser.parse_args()
    args.output_root = args.output_root.expanduser()
    args.output_root.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='c3_replay_bag_', dir=args.output_root))
    try:
        result = run(args, out)
        marker, code = 'C3_REPLAY_BAG_PASS', 0
    except Exception as error:
        result = dict(status='error',error=str(error),runner_sha256=C.sha(Path(__file__)))
        marker, code = 'C3_REPLAY_BAG_FAIL', 1
    (out / 'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    page = '<meta charset="utf-8"><h1>D50 C3 단일 재생 bag 준비</h1><p>원본 센서·지도·TF·clock과 검출을 원래 기록 시각으로 결합하고 메시지 바이트·개수·QoS를 재검사합니다. GT 제외. 추론·ROS 재생·Fusion/Risk/제어·20Hz 검증은 수행하지 않습니다.</p>'
    page += '<p>상태: ' + escape(result['status']) + '</p><pre>'
    page += escape(json.dumps({k:result[k] for k in ('source_frames','aligned_detection_frames','topic_counts','empty_detection_messages','detection_boxes','output_bag')} if code == 0 else result,ensure_ascii=False,indent=2)) + '</pre>'
    (out / 'index.html').write_text(page)
    print('REPORT_HTML=' + str(out/'index.html') + '\nRESULT_DIR=' + str(out) + '\n' + marker, flush=True)
    return code


if __name__ == '__main__':
    raise SystemExit(main())
