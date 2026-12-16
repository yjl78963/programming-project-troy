#!/usr/bin/env python3
"""MCAP readiness self-check or explicit four-topic read; no sensor accuracy claim."""
import argparse
from collections import Counter
from copy import deepcopy
import gc
import hashlib
import json
import math
from pathlib import Path
import tempfile

import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.utilities import get_message
from pp_msgs.msg import Actor, ActorArray, EgoState, SimEvent
from rosgraph_msgs.msg import Clock
import yaml

TYPES={'/ego/state':'pp_msgs/msg/EgoState','/clock':'rosgraph_msgs/msg/Clock',
       '/sim/gt/actors':'pp_msgs/msg/ActorArray','/sim/events':'pp_msgs/msg/SimEvent'}


def require(condition,reason):
    if not condition: raise ValueError(reason)


def ns(value):
    require(value.sec>=0 and 0<=value.nanosec<1_000_000_000,'INVALID_STAMP')
    return value.sec*1_000_000_000+value.nanosec


def digest(path):
    result=hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda:stream.read(1024*1024),b''): result.update(chunk)
    return result.hexdigest()


def files(bag):
    bag=Path(bag).expanduser().resolve()
    meta=(bag/'metadata.yaml').resolve()
    require(meta.is_relative_to(bag),'OUTSIDE_BAG_METADATA')
    if not meta.is_file(): raise FileNotFoundError('BAG_DATA_NOT_RECEIVED: '+str(meta))
    data=yaml.safe_load(meta.read_text())['rosbag2_bagfile_information']
    require(data['storage_identifier']=='mcap','EXPECTED_MCAP_STORAGE')
    names=data['relative_file_paths']
    require(isinstance(names,list) and names and all(isinstance(n,str) and n for n in names),'INVALID_FILE_LIST')
    paths=[meta]
    for name in names:
        path=(bag/name).resolve()
        require(path.is_relative_to(bag),'OUTSIDE_BAG_FILE')
        if not path.is_file(): raise FileNotFoundError('BAG_DATA_NOT_RECEIVED: '+str(path))
        require(path.stat().st_size>0,'EMPTY_MCAP_DATA')
        paths.append(path)
    require(len(set(paths))==len(paths),'DUPLICATE_BAG_FILE')
    return bag,paths


def probe(bag,max_messages=10000):
    bag,paths=files(bag)
    require('mcap' in rosbag2_py.get_registered_readers(),'MCAP_PLUGIN_MISSING')
    require({'visible_pixels','visible_bbox'}<=set(Actor.get_fields_and_field_types()),
            'ACTOR_INTERFACE_MISMATCH: rebuild pp_msgs and source install/setup.bash')
    before={str(p.relative_to(bag)):digest(p) for p in paths}
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    types={t.name:t.type for t in reader.get_all_topics_and_types()}
    require(all(types.get(t)==name for t,name in TYPES.items()),'MISSING_OR_WRONG_REQUIRED_TOPIC_TYPE')
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(TYPES)))
    classes={t:get_message(name) for t,name in TYPES.items()}
    counts=Counter(); ego={}; gt={}; clocks=set(); events=[]; previous=None; empty_gt=0
    last_clock=0; first_visible=None
    while reader.has_next():
        require(sum(counts.values())<max_messages,'SCAN_LIMIT_REACHED')
        topic,raw,_=reader.read_next()
        msg=deserialize_message(raw,classes[topic]); counts[topic]+=1
        if topic=='/clock':
            value=ns(msg.clock)
            require(value>last_clock and value not in clocks,'INVALID_OR_DUPLICATE_CLOCK')
            last_clock=value
            clocks.add(value)
            continue
        stamp=ns(msg.header.stamp)
        require(msg.header.frame_id=='map' and stamp>0,'INVALID_MAP_HEADER:'+topic)
        if topic=='/ego/state':
            require(msg.tick not in ego,'DUPLICATE_EGO_TICK')
            require(previous is None or (msg.tick==previous[0]+1 and stamp>previous[1]),'EGO_GAP_OR_TIME_REWIND')
            require(all(math.isfinite(v) for v in (msg.speed,msg.accel,msg.yaw_rate,msg.route_s)),'INVALID_EGO_VALUES')
            ego[msg.tick]=stamp; previous=(msg.tick,stamp)
        elif topic=='/sim/gt/actors':
            require(msg.tick not in gt,'DUPLICATE_GT_TICK')
            gt[msg.tick]=stamp; empty_gt+=not msg.actors
            ids=set()
            for actor in msg.actors:
                require(actor.carla_id not in ids,'DUPLICATE_GT_ID'); ids.add(actor.carla_id)
                require(len(actor.visible_bbox)==4 and all(math.isfinite(v) for v in actor.visible_bbox),'INVALID_GT_BBOX')
                if actor.visible_pixels:
                    x0,y0,x1,y1=actor.visible_bbox
                    require(0<=x0<x1 and 0<=y0<y1,'INVALID_VISIBLE_GT_BBOX')
                    if first_visible is None:
                        first_visible=dict(pixels=int(actor.visible_pixels),bbox=[float(v) for v in actor.visible_bbox])
        else:
            events.append((msg.tick,stamp,msg.event))
    require(len(ego)>=2,'INSUFFICIENT_EGO_MESSAGES')
    require(set(ego.values())==clocks,'EGO_CLOCK_STAMP_MISMATCH')
    require(gt==ego,'GT_TICK_STAMP_MISMATCH')
    require(all(ego.get(tick)==stamp for tick,stamp,_ in events),'EVENT_TICK_STAMP_MISMATCH')
    after={str(p.relative_to(bag)):digest(p) for p in paths}
    require(before==after,'BAG_CHANGED_DURING_READ')
    return dict(status='basic_read_pass',source_bag=str(bag),selected_topic_counts=dict(counts),
                ego_ticks=len(ego),empty_gt_arrays=empty_gt,first_visible_gt=first_visible,
                event_names=[name for _,_,name in events],
                file_sha256=after,complete_selected_scan=True,origin='unverified',
                full_sensor_audit_completed=False,real_sensor_accuracy_verified=False)


def write_fixture(path,*,duplicate=False,wrong_gt=False,wrong_clock=False):
    writer=rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    for topic,name in TYPES.items():
        writer.create_topic(rosbag2_py.TopicMetadata(name=topic,type=name,serialization_format='cdr'))
    for tick in range(1,6):
        ego=EgoState(tick=tick,speed=1.0)
        ego.header.frame_id='map'; ego.header.stamp.sec=10
        ego.header.stamp.nanosec=tick*50_000_000; ego.pose.orientation.w=1.0
        actor=Actor(carla_id=7,type='walker',visible_pixels=12,visible_bbox=[1.0,2.0,4.0,6.0])
        actor.pose.orientation.w=1.0; actor.pose.position.x=10.0
        gt=ActorArray(header=deepcopy(ego.header),tick=tick,actors=[actor])
        if wrong_gt and tick==3: gt.header.stamp.nanosec+=1
        clock=Clock(clock=deepcopy(ego.header.stamp))
        if wrong_clock and tick==3: clock.clock.sec=1
        rows=[('/clock',clock),('/ego/state',ego),('/sim/gt/actors',gt)]
        if tick in (1,5):
            rows.append(('/sim/events',SimEvent(header=deepcopy(ego.header),tick=tick,
                         event='scenario_start' if tick==1 else 'route_finished')))
        for topic,msg in rows:
            writer.write(topic,serialize_message(msg),ns(ego.header.stamp)+1_000_000_000_000)
            if duplicate and topic=='/ego/state' and tick==3:
                writer.write(topic,serialize_message(msg),ns(ego.header.stamp)+1_000_000_000_001)
    del writer; gc.collect()


def self_check(out):
    require('mcap' in rosbag2_py.get_registered_writers(),'MCAP_WRITER_PLUGIN_MISSING')
    require({'visible_pixels','visible_bbox'}<=set(Actor.get_fields_and_field_types()),
            'ACTOR_INTERFACE_MISMATCH: check Actor.msg, rebuild pp_msgs, and source install/setup.bash')
    good=out/'synthetic_mcap'; write_fixture(good)
    result=probe(good)
    require(result['ego_ticks']==5 and result['selected_topic_counts']['/sim/gt/actors']==5,'ROUNDTRIP_FAILED')
    require(result['first_visible_gt']==dict(pixels=12,bbox=[1.0,2.0,4.0,6.0]),'ACTOR_FIELDS_ROUNDTRIP_FAILED')
    result['origin']='synthetic_self_check'
    print('DATA_ORIGIN=synthetic_self_check',flush=True)
    print('PASS mcap_pp_msgs_roundtrip',flush=True)
    for name,options,reason in [('duplicate',dict(duplicate=True),'DUPLICATE_EGO_TICK'),
                                ('wrong_gt',dict(wrong_gt=True),'GT_TICK_STAMP_MISMATCH'),
                                ('wrong_clock',dict(wrong_clock=True),'INVALID_OR_DUPLICATE_CLOCK')]:
        path=out/name; write_fixture(path,**options)
        try: probe(path)
        except ValueError as error: require(reason in str(error),'UNEXPECTED_ERROR:'+str(error))
        else: raise AssertionError('INVALID_FIXTURE_ACCEPTED:'+name)
        print('PASS rejects_'+name,flush=True)
    missing=out/'yaml_only'; missing.mkdir()
    (missing/'metadata.yaml').write_bytes((good/'metadata.yaml').read_bytes())
    try: probe(missing)
    except FileNotFoundError as error: require('BAG_DATA_NOT_RECEIVED' in str(error),'WRONG_MISSING_DATA_ERROR')
    else: raise AssertionError('YAML_ONLY_ACCEPTED')
    print('PASS rejects_yaml_only',flush=True)
    return dict(status='self_check_pass',scope='synthetic native MCAP and pp_msgs readiness only',
                checks_passed=5,external_recording_read=False,example=result)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    mode=parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--self-check',action='store_true'); mode.add_argument('--bag',type=Path)
    parser.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/day10')
    args=parser.parse_args(); args.output_root.mkdir(parents=True,exist_ok=True)
    out=Path(tempfile.mkdtemp(prefix='mcap_reader_',dir=args.output_root))
    try:
        report=self_check(out) if args.self_check else probe(args.bag)
        marker='MCAP_READER_SELF_CHECK_PASS' if args.self_check else 'MCAP_SAMPLE_READ_PASS'
        code=0
        if not args.self_check:
            print('SELECTED_COUNTS='+json.dumps(report['selected_topic_counts']),flush=True)
            print('EVENT_NAMES='+json.dumps(report['event_names']),flush=True)
    except FileNotFoundError as error:
        report=dict(status='data_missing',error=str(error)); marker='BAG_DATA_NOT_RECEIVED'; code=2
        print('ERROR: '+str(error),flush=True)
    except Exception as error:
        report=dict(status='error',error=str(error)); marker='MCAP_READER_ERROR'; code=1
        print('ERROR: '+str(error),flush=True)
    (out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print('REAL_SENSOR_ACCURACY=NOT_EVALUATED',flush=True)
    print('RESULT_DIR='+str(out),flush=True)
    print(marker,flush=True)
    return code


if __name__=='__main__':
    raise SystemExit(main())
