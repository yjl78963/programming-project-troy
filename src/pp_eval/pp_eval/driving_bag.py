"""Read-only bridge-bag conversion. No GT geometry or host timing is inferred."""
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
import tempfile

from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message
import yaml

from . import driving_json as io
from . import driving_metrics_core as core

EGO, CLOCK, EVENTS = '/ego/state', '/clock', '/sim/events'
TYPES = {EGO:'pp_msgs/msg/EgoState', CLOCK:'rosgraph_msgs/msg/Clock', EVENTS:'pp_msgs/msg/SimEvent'}


def stamp(value):
    if value.sec < 0 or not 0 <= value.nanosec < 1_000_000_000:
        raise ValueError('INVALID_STAMP')
    return value.sec*1_000_000_000+value.nanosec


def sha(path):
    result = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024*1024), b''):
            result.update(chunk)
    return result.hexdigest()


def read_run(bag, metadata, policy, *, max_messages=100000):
    if type(max_messages) is not int or max_messages < 1:
        raise ValueError('INVALID_SCAN_LIMIT')
    bag = Path(bag).expanduser().resolve()
    meta = (bag/'metadata.yaml').resolve()
    if not meta.is_relative_to(bag):
        raise ValueError('OUTSIDE_BAG_METADATA')
    initial = (meta.stat().st_size,meta.stat().st_mtime_ns)
    info = yaml.safe_load(meta.read_text())['rosbag2_bagfile_information']
    names = info['relative_file_paths']
    if not isinstance(names,list) or not names or not all(isinstance(n,str) and n for n in names):
        raise ValueError('INVALID_BAG_FILE_LIST')
    if info['storage_identifier'] not in ('sqlite3','mcap'):
        raise ValueError('UNSUPPORTED_STORAGE_ID')
    files = [meta]
    for name in names:
        path = (bag/name).resolve()
        if not path.is_relative_to(bag) or not path.is_file() or path in files:
            raise ValueError('MISSING_DUPLICATE_OR_OUTSIDE_BAG_FILE')
        files.append(path)
    if len(files) < 2:
        raise ValueError('NO_BAG_DATA_FILES')
    before = [(p.stat().st_size,p.stat().st_mtime_ns) for p in files]
    if before[0] != initial:
        raise ValueError('BAG_CHANGED_DURING_READ')
    if info['storage_identifier'] not in rosbag2_py.get_registered_readers():
        raise ValueError('STORAGE_PLUGIN_MISSING:'+str(info['storage_identifier']))
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id=info['storage_identifier']),
                rosbag2_py.ConverterOptions('',''))
    types = {t.name:t.type for t in reader.get_all_topics_and_types()}
    for topic, expected in TYPES.items():
        if types.get(topic) != expected:
            raise ValueError('MISSING_OR_WRONG_TOPIC_TYPE:'+topic)
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(TYPES)))
    counts = dict.fromkeys(TYPES,0)
    ego, events, clocks, last_clock = [], [], set(), -1
    classes = {t:get_message(name) for t,name in TYPES.items()}
    while reader.has_next():
        if sum(counts.values()) >= max_messages:
            raise ValueError('SCAN_LIMIT_REACHED')
        topic, raw, _ = reader.read_next()
        message = deserialize_message(raw,classes[topic])
        counts[topic] += 1
        if topic == CLOCK:
            value = stamp(message.clock)
            if value <= 0 or value < last_clock:
                raise ValueError('CLOCK_NOT_READY_OR_REWIND')
            last_clock = value
            clocks.add(value)
        else:
            if message.header.frame_id != 'map' or stamp(message.header.stamp) <= 0:
                raise ValueError('INVALID_HEADER:'+topic)
            (ego if topic == EGO else events).append(message)
    if len(ego) < 2:
        raise ValueError('INSUFFICIENT_EGO_MESSAGES')
    for previous, current in zip(ego,ego[1:]):
        if current.tick != previous.tick+1 or stamp(current.header.stamp) <= stamp(previous.header.stamp):
            raise ValueError('EGO_GAP_DUPLICATE_OR_SESSION_REWIND')
    indexed = {m.tick:m for m in ego}
    if any(stamp(m.header.stamp) not in clocks for m in ego):
        raise ValueError('EGO_CLOCK_STAMP_MISSING')
    for event in events:
        if (event.tick not in indexed or event.header != indexed[event.tick].header
                or not math.isfinite(event.value)):
            raise ValueError('ORPHAN_OR_MISMATCHED_EVENT')
    starts = [m for m in events if m.event == 'scenario_start']
    finishes = [m for m in events if m.event == 'route_finished']
    if len(starts) != 1 or len(finishes) > 1:
        raise ValueError('MISSING_START_OR_MULTIPLE_SESSIONS')
    first = starts[0].tick
    last = finishes[0].tick if finishes else ego[-1].tick
    if last <= first:
        raise ValueError('INVALID_SCENARIO_INTERVAL')
    samples = tuple(core.Sample(m.tick,stamp(m.header.stamp),m.speed,m.accel)
                    for m in ego if first <= m.tick <= last)
    collisions = tuple(core.Collision(f'collision:{e.tick}:{e.actor_id}',stamp(e.header.stamp))
                       for e in events if e.event == 'collision' and first <= e.tick <= last)
    run = core.Run(**metadata,samples=samples,completed=bool(finishes),collisions=collisions)
    core.evaluate(run,policy)
    hashes = {str(p.relative_to(bag)):sha(p) for p in files}
    if before != [(p.stat().st_size,p.stat().st_mtime_ns) for p in files]:
        raise ValueError('BAG_CHANGED_DURING_READ')
    evidence = dict(bag=str(bag),storage_id=info['storage_identifier'],selected_topic_counts=counts,
                    complete_selected_scan=True,first_tick=first,last_tick=last,
                    route_finished_received=bool(finishes),file_sha256=hashes,
                    collision_log_complete_declared=metadata['collision_log_complete'],
                    unprovided_metrics=['front_clearance_m','processing_ns'])
    return run,evidence


def convert(manifest_path,output_root,*,max_messages=100000):
    path = Path(manifest_path).expanduser().resolve()
    with path.open('rb') as stream:
        raw = stream.read(io.MAX_BYTES+1)
    if len(raw) > io.MAX_BYTES:
        raise ValueError('MANIFEST_TOO_LARGE')
    data = json.loads(raw.decode('utf-8-sig'),object_pairs_hook=io.pairs,
                      parse_float=io.number,parse_constant=io.constant)
    io.keys(data,'schema_version policy runs','manifest')
    if type(data['schema_version']) is not int or data['schema_version'] != 1:
        raise ValueError('UNSUPPORTED_MANIFEST_VERSION')
    io.keys(data['policy'],'v_stop_mps stop_hold_s max_sample_gap_s','policy')
    policy = core.Policy(**data['policy'])
    if not isinstance(data['runs'],list) or len(data['runs']) != 3:
        raise ValueError('THREE_BAG_RUNS_REQUIRED')
    runs, evidence, paths = [], [], set()
    for item in data['runs']:
        io.keys(item,'''bag_path run_id method scenario_id condition_id seed origin start_gate
                       finish_gate collision_log_complete''','manifest.run')
        if not isinstance(item['bag_path'],str) or not item['bag_path'].strip():
            raise ValueError('INVALID_BAG_PATH')
        if item['start_gate'] != 'scenario_start' or item['finish_gate'] != 'route_finished':
            raise ValueError('ONLY_SCENARIO_EVENT_GATES_SUPPORTED')
        bag = Path(item['bag_path']).expanduser()
        bag = (bag if bag.is_absolute() else path.parent/bag).resolve()
        if bag in paths:
            raise ValueError('SAME_BAG_REUSED_FOR_MULTIPLE_METHODS')
        paths.add(bag)
        metadata = {k:v for k,v in item.items() if k != 'bag_path'}
        run, source = read_run(bag,metadata,policy,max_messages=max_messages)
        runs.append(run); evidence.append(source)
    core.compare(runs,policy)
    document = dict(schema_version=1,units=dict(io.UNITS),policy=asdict(policy),runs=[asdict(r) for r in runs])
    output_root = Path(output_root).expanduser().resolve()
    if any(output_root.is_relative_to(bag) for bag in paths):
        raise ValueError('OUTPUT_INSIDE_SOURCE_BAG')
    output_root.mkdir(parents=True,exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='driving_bag_conversion_',dir=output_root))
    (out/'manifest_snapshot.json').write_bytes(raw)
    input_path = out/'comparison_input.json'
    input_path.write_text(json.dumps(document,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    evaluation, report = io.write_report(input_path,out/'evaluations')
    result = dict(status='converted',manifest_sha256=hashlib.sha256(raw).hexdigest(),
                  converter_sha256=sha(Path(__file__)),sources=evidence,
                  origin_declared=report['comparison']['origin'],closed_loop_provenance_verified=False,
                  evaluation_dir=str(evaluation),comparison_input=str(input_path))
    (out/'conversion_report.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    return out,result
