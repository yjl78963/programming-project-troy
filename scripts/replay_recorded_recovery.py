#!/usr/bin/env python3
"""Replay recorded CDR inputs into the patched ROS nodes; emit per-tick evidence.

Inputs are aligned by their recorded headers, not original DDS arrival delays.
Recorded ego motion is fixed; this is not a counterfactual collision/closed-loop test.
"""
import argparse
from collections import Counter
import csv
import hashlib
from html import escape
import json
from pathlib import Path
import re
import sqlite3
import tempfile
import time

ROOT=Path(__file__).resolve().parents[1]
COMMON={'/ego/state','/clock','/tf','/tf_static'}
CONTEXT={'/map/route','/map/zones','/tf_static'}
LIDAR=COMMON|CONTEXT|{'/ego/lidar/points'}
AEB=COMMON|{'/ego/lidar/points','/ego/camera/front/image_raw','/ego/camera/front/camera_info',
            '/perception/detections','/planning/zone_info'}


def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for data in iter(lambda:f.read(8*1024*1024),b''):h.update(data)
    return h.hexdigest()


def source_files(path):
    if not path.exists():raise ValueError('RECORDING_NOT_AVAILABLE:'+str(path))
    files=[path] if path.is_file() else list(path.glob('*.mcap'))+list(path.glob('*.db3'))
    if not files or any(p.suffix not in ('.mcap','.db3') for p in files):raise ValueError('UNPACK_A_SINGLE_BAG_FIRST')
    if len({p.suffix for p in files})!=1:raise ValueError('MIXED_BAG_FORMATS')
    return sorted(files,key=lambda p:[int(s) if s.isdigit() else s for s in re.split(r'(\d+)',p.name)])


def records(files,topics):
    for path in files:
        if path.suffix=='.db3':
            with sqlite3.connect(path.resolve().as_uri()+'?mode=ro',uri=True) as db:
                kinds={i:(n,t) for i,n,t in db.execute('select id,name,type from topics') if n in topics}
                if not kinds:continue
                query='select topic_id,data,timestamp from messages where topic_id in ('+','.join('?' for _ in kinds)+') order by timestamp,id'
                for identity,data,stamp in db.execute(query,tuple(kinds)):
                    if identity in kinds:
                        name,kind=kinds[identity];yield name,kind,bytes(data),int(stamp)
        else:
            try:
                from mcap.reader import make_reader
            except ModuleNotFoundError as error:
                if error.name not in ('mcap', 'mcap.reader'):
                    raise
                # Humble's native MCAP plugin can read the same original CDR
                # without requiring a second Python MCAP implementation.
                yield from native_mcap_records(path, topics)
                continue
            with path.open('rb') as f:
                for schema,channel,msg in make_reader(f).iter_messages(topics=topics):
                    if schema is None or channel.message_encoding!='cdr':raise ValueError('TYPED_CDR_REQUIRED')
                    yield channel.topic,schema.name,bytes(msg.data),int(msg.log_time)


def native_mcap_records(path, topics):
    import rosbag2_py
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    kinds = {}
    for metadata in reader.get_all_topics_and_types():
        if metadata.name in topics:
            if metadata.serialization_format != 'cdr':
                raise ValueError('TYPED_CDR_REQUIRED')
            kinds[metadata.name] = metadata.type
    reader.set_filter(rosbag2_py.StorageFilter(topics=sorted(kinds)))
    if not kinds:
        return
    while reader.has_next():
        name, data, stamp = reader.read_next()
        if name in kinds:
            yield name, kinds[name], bytes(data), int(stamp)


def ns(stamp):return stamp.sec*10**9+stamp.nanosec


def index_recording(files,topics,target):
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    db=sqlite3.connect(target)
    db.execute('create table inputs(id integer primary key,topic text,kind text,log_ns integer,stamp_ns integer,tick integer,data blob)')
    counts=Counter();types={};classes={};total=0
    for topic,kind,data,log_ns in records(files,topics):
        if topic in types and types[topic]!=kind:raise ValueError('TOPIC_TYPE_CHANGED:'+topic)
        types[topic]=kind
        cls=classes.setdefault(kind,get_message(kind));msg=deserialize_message(data,cls)
        # Bool estop/reset inputs have no Header. Their causal order is log_ns,
        # not a fabricated simulation stamp; policy replay handles them as events.
        stamp=(ns(msg.clock) if topic=='/clock' else ns(msg.header.stamp) if hasattr(msg,'header')
               else 0 if topic in ('/system/estop','/system/reset')
               else max((ns(t.header.stamp) for t in msg.transforms),default=0))
        tick=int(msg.tick) if hasattr(msg,'tick') else None
        db.execute('insert into inputs(topic,kind,log_ns,stamp_ns,tick,data) values(?,?,?,?,?,?)',(topic,kind,log_ns,stamp,tick,data))
        counts[topic]+=1;total+=len(data)
        if total>24*1024**3:raise ValueError('INPUT_INDEX_EXCEEDS_24_GIB')
    db.execute('create index by_stamp on inputs(stamp_ns,topic)');db.execute('create index by_log on inputs(log_ns,topic)')
    db.commit()
    return db,dict(counts),types


class Replay:
    def __init__(self,mode,types,*,metadata_only=False,positive_clearance=False):
        import rclpy
        from rclpy.parameter import Parameter
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
        from rosidl_runtime_py.utilities import get_message
        from diagnostic_msgs.msg import DiagnosticArray
        from pp_msgs.msg import ZoneInfo,ObjectArray,SpeedRequest
        self.rclpy=rclpy;rclpy.init(args=[]);self.mode=mode
        p=lambda n,v:Parameter(n,value=v)
        self.nodes=[]
        if mode=='lidar':
            from pp_planning.lidar_zone_trial import LidarZoneInfoManager
            self.nodes.append(LidarZoneInfoManager(parameter_overrides=[p('use_sim_time',True),p('lidar_sparse_recovery',True),p('positive_clearance',positive_clearance)]))
        else:
            from pp_tracking.partial_fusion import PartialObservationFusion
            if metadata_only:
                from pp_tracking.recorded_fusion import RecordedDetectionFusion
                PartialObservationFusion=RecordedDetectionFusion
            from pp_integration.context import flat_ground
            from pp_safety.partial_aeb_trial import PartialObservationAeb
            self.nodes.append(PartialObservationFusion(cli_args=['--ros-args','--params-file',str(ROOT/'src/pp_bringup/config/fusion_tracker.yaml')],
                ground_provider=flat_ground(0.),feet_provider=lambda e,d:None,scope='recorded_input_replay'))
            self.nodes.append(PartialObservationAeb(parameter_overrides=[p('use_sim_time',True),p('ego_speed_negative_tolerance',.2),p('max_tilt',.05),p('max_yaw_rate',.05)]))
        self.probe=rclpy.create_node('recorded_recovery_probe');self.executor=SingleThreadedExecutor()
        for node in [*self.nodes,self.probe]:self.executor.add_node(node)
        self.outputs={};self.statuses={};self.status_history={};self.pubs={};self.classes={}
        for topic,kind in types.items():
            qos=QoSProfile(depth=30,reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL if topic in CONTEXT else DurabilityPolicy.VOLATILE)
            cls=get_message(kind);self.classes[topic]=cls;self.pubs[topic]=self.probe.create_publisher(cls,topic,qos)
        for topic,cls in [('/planning/zone_info',ZoneInfo)] if mode=='lidar' else [('/perception/objects',ObjectArray),('/planning/speed_requests',SpeedRequest)]:
            self.probe.create_subscription(cls,topic,lambda m,t=topic:self.outputs.setdefault((t,int(m.tick)),[]).append(m),30)
        for topic in (('/planning/occluder_status',) if mode=='lidar' else ('/perception/fusion_status','/planning/aeb_status')):
            def receive(msg,t=topic):
                for item in msg.status:
                    values={v.key:v.value for v in item.values};tick=values.get('tick')
                    if tick is not None:
                        values['reason']=item.message;self.statuses[(t,int(tick))]=values
                        self.status_history.setdefault((t,int(tick)),[]).append(dict(
                            stamp_ns=ns(msg.header.stamp),values=dict(values)))
            self.probe.create_subscription(DiagnosticArray,topic,receive,30)
        deadline=time.monotonic()+4.
        while time.monotonic()<deadline:
            self.executor.spin_once(timeout_sec=.01)
            if all(pub.get_subscription_count()>0 for pub in self.pubs.values()):break
        if self.probe.count_publishers('/ego/state')!=1:raise ValueError('REPLAY_REQUIRES_ISOLATED_ROS_DOMAIN')

    def send(self,topic,data):
        from rclpy.serialization import deserialize_message
        self.pubs[topic].publish(deserialize_message(data,self.classes[topic]))
    def flush(self,seconds=.015):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:self.executor.spin_once(timeout_sec=.002)
    def close(self):
        self.executor.shutdown()
        for node in [*self.nodes,self.probe]:node.destroy_node()
        if self.rclpy.ok():self.rclpy.shutdown()


def execute(args,out):
    from rclpy.serialization import deserialize_message
    from pp_msgs.msg import EgoState
    files=source_files(args.bag);before={str(p):digest(p) for p in files}
    parent=args.bag if args.bag.is_dir() else args.bag.parent
    if out.resolve().is_relative_to(parent.resolve()):raise ValueError('OUTPUT_MUST_BE_OUTSIDE_SOURCE_BAG')
    if (parent/'.synthetic_fixture.json').exists() and not args.synthetic_fixture:
        raise ValueError('SYNTHETIC_INPUT_REQUIRES_FIXTURE_MODE')
    topics=LIDAR if args.mode=='lidar' else AEB
    index=out/'input_index.sqlite3';db,counts,types=index_recording(files,topics,index)
    missing=sorted(topics-set(counts))
    if missing:raise ValueError('REQUIRED_TOPICS_NOT_RECORDED:'+','.join(missing))
    egos=list(db.execute("select log_ns,stamp_ns,tick,data from inputs where topic='/ego/state' order by log_ns,id"))
    seen={};ordered=[]
    for log,stamp,tick,data in egos:
        if tick in seen:
            if seen[tick]!=(stamp,data):raise ValueError('CONFLICTING_OR_MULTIPLE_SESSION_EGO')
            continue
        seen[tick]=(stamp,data);ordered.append((log,stamp,tick,data))
    replay=None;rows=[];context_sent=set()
    try:
        replay=Replay(args.mode,types)
        for log,stamp,tick,data in ordered:
            ego=deserialize_message(data,EgoState)
            for identity,topic,context in db.execute("select id,topic,data from inputs where topic in ('/tf_static','/map/route','/map/zones') and log_ns<=? order by log_ns,id",(log,)):
                if identity not in context_sent:replay.send(topic,context);context_sent.add(identity)
            clocks=list(db.execute("select data from inputs where topic='/clock' and stamp_ns=? order by id",(stamp,)))
            if clocks:replay.send('/clock',clocks[-1][0]);replay.flush()
            packets=list(db.execute("select topic,tick,data from inputs where stamp_ns=? and topic not in ('/clock','/ego/state','/tf_static','/map/route','/map/zones') order by id",(stamp,)))
            present={t for t,_,_ in packets}
            frame_required=(topics-COMMON-CONTEXT)|{'/clock'}
            missing_frame=sorted(frame_required-(present|({'/clock'} if clocks else set())))
            for topic,message_tick,packet in packets:
                if message_tick is not None and message_tick!=tick:continue
                replay.send(topic,packet)
            replay.flush();replay.send('/ego/state',data)
            deadline=time.monotonic()+1.2
            while time.monotonic()<deadline:
                replay.executor.spin_once(timeout_sec=.005)
                terminal=('/planning/occluder_status',tick) if args.mode=='lidar' else ('/planning/aeb_status',tick)
                if terminal in replay.statuses:
                    if args.mode=='lidar' and replay.statuses[terminal]['reason']!='PUBLISHED':continue
                    replay.flush();break
            infos=replay.outputs.get(('/planning/zone_info',tick),[])
            objects=replay.outputs.get(('/perception/objects',tick),[])
            requests=[m for m in replay.outputs.get(('/planning/speed_requests',tick),[]) if m.source=='aeb_baseline']
            cs=replay.statuses.get(('/planning/occluder_status',tick),{})
            fs=replay.statuses.get(('/perception/fusion_status',tick),{})
            aeb=replay.statuses.get(('/planning/aeb_status',tick),{})
            candidates=[dict(id=c.obstacle_id,s_start=c.s_start,s_end=c.s_end,lateral_gap=c.lateral_gap) for c in infos[-1].occlusions] if infos else []
            rows.append(dict(tick=tick,stamp_ns=stamp,ego_route_s=ego.route_s,ego_speed=ego.speed,
                candidates=candidates,zone_info_count=len(infos),objects_count=len(objects[-1].objects) if objects else None,
                objects_message_counts=[len(m.objects) for m in objects],
                fusion_status=fs.get('reason'),occluder_status=cs.get('reason'),ego_points_removed=cs.get('ego_points_removed'),
                aeb_status=aeb.get('reason'),raw_aeb_reason=aeb.get('raw_aeb_reason'),brake_hold_active=aeb.get('brake_hold_active'),
                aeb_request_speeds=[m.speed for m in requests],aeb_emergencies=[m.emergency for m in requests],
                missing_frame_inputs=missing_frame))
    finally:
        if replay is not None:replay.close()
        db.close()
    if any(digest(Path(p))!=h for p,h in before.items()):raise ValueError('SOURCE_CHANGED_DURING_REPLAY')
    selected=[r for r in rows if (args.start_tick is None or r['tick']>=args.start_tick) and (args.end_tick is None or r['tick']<=args.end_tick)]
    checks={};inconclusive=[]
    if not selected:inconclusive.append('NO_EGO_TICKS_IN_REQUESTED_WINDOW')
    if args.start_tick is not None and args.end_tick is not None:
        checks['target_tick_coverage']=set(range(args.start_tick,args.end_tick+1))=={r['tick'] for r in selected}
    checks['required_current_inputs_present']=all(not r['missing_frame_inputs'] for r in selected)
    if args.mode=='aeb':
        checks['no_empty_object_messages']=all(all(n!=0 for n in r['objects_message_counts']) for r in selected)
        checks['at_least_one_nonempty_object_output']=any((r['objects_count'] or 0)>0 for r in selected)
        checks['all_missing_objects_explained']=all(r['objects_count'] is not None or
            (r['fusion_status'] or '').startswith('UNLOCALIZED_DETECTIONS_WITHHELD') for r in selected)
        checks['no_free_speed_during_brake_hold']=all(not any(v>0 for v in r['aeb_request_speeds'])
            for r in selected if r['brake_hold_active']=='True')
        checks['AEB_status_every_target_tick']=all(r['aeb_status'] for r in selected)
        checks['TTC_trigger_observed']=any((r['raw_aeb_reason'] or '').startswith('AEB_TTC') for r in selected)
        active=False;safe_count=0;last_tick=None;brake_errors=[]
        for row in rows:
            reason=row['raw_aeb_reason'] or '';speed=row['ego_speed']
            used_speed=0. if -.2<=speed<0 else speed
            if last_tick is not None and row['tick']!=last_tick+1:safe_count=0
            if reason.startswith('AEB_TTC'):active=True;safe_count=0
            if active:
                if 0<=used_speed<.1:active=False;safe_count=0
                elif reason=='NO_TTC_TRIGGER' and (row['objects_count'] or 0)>0:
                    safe_count+=1
                    if safe_count>=3:active=False
                else:safe_count=0
                if active and (not row['aeb_request_speeds'] or any(v!=0. for v in row['aeb_request_speeds'])):
                    brake_errors.append(row['tick'])
            last_tick=row['tick']
        checks['recorded_TTC_braking_continuity']=not brake_errors
    else:
        identity=None;tracked=[]
        for row in selected:
            candidates=row['candidates']
            if identity is None:
                found=[c for c in candidates if abs(c['s_start']-52.)<=.5 and abs(c['s_end']-58.)<=.5 and .2<=c['lateral_gap']<=.5]
                if found:identity=found[0]['id']
            if identity is not None and row['ego_route_s']<=61.:
                tracked.append([c for c in candidates if c['id']==identity])
        checks['target_van_found']=identity is not None
        checks['target_identity_and_interval_retained']=bool(tracked) and all(len(v)==1 and
            abs(v[0]['s_start']-52.)<=.5 and abs(v[0]['s_end']-58.)<=.5 for v in tracked)
        checks['target_lateral_gap_point2_to_point5']=bool(tracked) and all(v and .2<=v[0]['lateral_gap']<=.5 for v in tracked)
        checks['ZoneInfo_every_target_tick']=all(r['zone_info_count'] for r in selected)
    columns=['tick','stamp_ns','ego_route_s','ego_speed','s_start','s_end','lateral_gap','candidates','zone_info_count','objects_count','objects_message_counts','fusion_status','occluder_status','ego_points_removed','aeb_status','raw_aeb_reason','brake_hold_active','aeb_request_speeds','aeb_emergencies','missing_frame_inputs']
    with (out/'ticks.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=columns,lineterminator='\n');writer.writeheader()
        for row in rows:
            value=dict(row);first=row['candidates'][0] if row['candidates'] else {}
            value.update({k:first.get(k) for k in ('s_start','s_end','lateral_gap')})
            for k,v in list(value.items()):
                if isinstance(v,(list,dict)):value[k]=json.dumps(v,separators=(',',':'))
            writer.writerow(value)
    status='inconclusive' if inconclusive else 'passed' if all(checks.values()) else 'failed'
    if not args.keep_index:index.unlink(missing_ok=True)
    return dict(status=status,mode=args.mode,input_label=args.source_label,source_files_sha256=before,
        input_topic_counts=counts,total_ego_ticks=len(rows),target_ticks=len(selected),checks=checks,inconclusive_reasons=inconclusive,
        synthetic_fixture=args.synthetic_fixture,real_recorded_replay_claim=not args.synthetic_fixture,
        input_origin_independently_verified=False,source_mutated=False,original_DDS_timing_reproduced=False,
        closed_loop_or_collision_prevention_evaluated=False,ticks_csv=str(out/'ticks.csv'))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag',type=Path,required=True);parser.add_argument('--mode',choices=['lidar','aeb'],required=True)
    parser.add_argument('--source-label',required=True);parser.add_argument('--start-tick',type=int);parser.add_argument('--end-tick',type=int)
    parser.add_argument('--synthetic-fixture',action='store_true');parser.add_argument('--keep-index',action='store_true')
    parser.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/recorded_recovery_replay')
    args=parser.parse_args();args.bag=args.bag.expanduser().resolve();args.output_root.mkdir(parents=True,exist_ok=True)
    if args.start_tick is not None and args.end_tick is not None and args.start_tick>args.end_tick:parser.error('start-tick exceeds end-tick')
    out=Path(tempfile.mkdtemp(prefix='recorded_replay_',dir=args.output_root))
    try:result=execute(args,out)
    except Exception as error:result=dict(status='inconclusive',error=type(error).__name__+':'+str(error),real_recorded_replay_claim=False)
    result['source_code_sha256']={n:digest(ROOT/n) for n in ('src/pp_safety/pp_safety/partial_aeb_trial.py',
        'src/pp_safety/pp_safety/aeb_brake_hold.py','src/pp_tracking/pp_tracking/partial_position_core.py',
        'src/pp_tracking/pp_tracking/partial_fusion.py','src/pp_planning/pp_planning/lidar_zone_trial.py',
        'src/pp_planning/pp_planning/lidar_occluder_core.py','scripts/replay_recorded_recovery.py')}
    (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    (out/'index.html').write_text('<meta charset="utf-8"><h1>Recorded input replay</h1><pre>'+escape(json.dumps(result,ensure_ascii=False,indent=2))+'</pre>')
    passed=result['status']=='passed';label='SYNTHETIC_REPLAY_HARNESS' if args.synthetic_fixture else 'RECORDED_REPLAY_CHECK'
    print('REPORT_HTML='+str(out/'index.html')+'\nRESULT_DIR='+str(out)+'\n'+label+('_PASS' if passed else '_'+result['status'].upper()),flush=True)
    return 0 if passed else 2 if result['status']=='inconclusive' else 1


if __name__=='__main__':raise SystemExit(main())
