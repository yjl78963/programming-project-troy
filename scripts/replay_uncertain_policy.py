#!/usr/bin/env python3
"""Read-only original CDR -> actual Fusion/Zone/Health/Risk/Supervisor nodes.

Recorded detections are reused. Old objects, Risk, targets, control and GT are
never inputs. Fixed recorded ego motion cannot prove restart/collision/completion.
"""
import argparse
from collections import Counter
import csv
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import sqlite3
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from replay_recorded_recovery import digest, source_files, index_recording, ns

INPUTS={'/clock','/ego/state','/ego/camera/front/image_raw','/ego/camera/front/camera_info',
    '/ego/lidar/points','/perception/detections','/tf','/tf_static','/map/route','/map/zones',
    '/perception/rule_detections','/system/estop','/system/reset'}
REQUIRED=INPUTS-{'/perception/rule_detections','/system/estop','/system/reset','/tf'}
CONSTANT={'/tf_static','/map/route','/map/zones'}
EVENTS={'/system/estop','/system/reset'}


def write(path,data):
    path.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n')


def stats(values):
    if not values:return dict(count=0,mean=None,p50=None,p95=None,maximum=None)
    values=sorted(values)
    def percentile(q):
        x=(len(values)-1)*q;i=int(x);j=min(i+1,len(values)-1)
        if i==j:return values[i]
        return values[i]*(j-x)+values[j]*(x-i)
    return dict(count=len(values),mean=sum(values)/len(values),p50=percentile(.5),
                p95=percentile(.95),maximum=values[-1])


def stable_move_tail(rows, allowed, duration_ns=1_000_000_000):
    """Include the sample bracketing one second, including ROS stamp rounding.

    Selecting stamp >= end-1s loses the boundary sample when 50ms simulator
    increments round upwards by 1ns. Continuity and every request still matter.
    """
    if not rows:return False
    end=rows[-1]['stamp_ns'];previous=None
    for row in reversed(rows):
        if row['tick'] not in allowed:return False
        if previous is not None and (previous['tick']!=row['tick']+1
                or not 0<previous['stamp_ns']-row['stamp_ns']<=250_000_000):return False
        if end-row['stamp_ns']>=duration_ns:return True
        previous=row
    return False


def input_index(args,out,plan):
    """Reuse only an immutable hash-bound whitelist index, never old decisions."""
    cached=getattr(args,'input_index',None)
    if cached is None:
        path=out/'input_index.sqlite'
        db,counts,types=index_recording([Path(p) for p in plan['files']],INPUTS,path)
        manifest=dict(schema='troy.policy-input-index.v1',bag_sha256=plan['bag_sha256'],
            index_sha256=digest(path),counts=counts,types=types,inputs=sorted(INPUTS))
        write(path.with_suffix('.manifest.json'),manifest)
        return db,counts,types
    cached=cached.resolve()
    manifest=json.loads(cached.with_suffix('.manifest.json').read_text())
    if (manifest.get('schema')!='troy.policy-input-index.v1'
            or manifest.get('bag_sha256')!=plan['bag_sha256']
            or manifest.get('inputs')!=sorted(INPUTS)
            or manifest.get('index_sha256')!=digest(cached)):
        raise ValueError('INPUT_INDEX_PROVENANCE_MISMATCH')
    db=sqlite3.connect(cached.as_uri()+'?mode=ro',uri=True)
    counts={};types={}
    try:
        for topic,kind,count in db.execute('select topic,kind,count(*) from inputs group by topic,kind'):
            if topic not in INPUTS or topic in types:raise ValueError('INPUT_INDEX_TOPIC_REJECTED')
            counts[topic]=count;types[topic]=kind
        if counts!=manifest['counts'] or types!=manifest['types']:
            raise ValueError('INPUT_INDEX_CONTENT_MISMATCH')
    except Exception:
        db.close();raise
    write(out/'reused_input_index.json',dict(path=str(cached),manifest=manifest))
    return db,counts,types


def preflight(args):
    import yaml
    files=source_files(args.bag)
    metadata=args.bag/'metadata.yaml' if args.bag.is_dir() else args.bag.parent/'metadata.yaml'
    if not metadata.is_file():raise ValueError('ORIGINAL_BAG_METADATA_REQUIRED')
    meta=yaml.safe_load(metadata.read_text())['rosbag2_bagfile_information']
    declared=meta.get('relative_file_paths',[])
    if sorted(Path(p).name for p in declared)!=sorted(p.name for p in files):
        raise ValueError('BAG_METADATA_FILE_SET_MISMATCH')
    hashes={str(p):digest(p) for p in files}
    capture=json.loads(args.capture.read_text())
    original_rules='rule_stops:=true' in capture.get('launch_command',[])
    base_only=getattr(args,'base_risk_only',False)
    if original_rules and not args.rules and not base_only:
        raise ValueError('ORIGINAL_RULES_REQUIRED: use --rules or explicit separate --base-risk-only scope')
    expected=set(capture.get('bag_files_sha256',capture.get('bag_sha256',{})).values())
    if not expected or not set(hashes.values()) <= expected:
        raise ValueError('ORIGINAL_CAPTURE_BAG_HASH_MISMATCH')
    counts={item['topic_metadata']['name']:item['message_count'] for item in meta['topics_with_message_count']}
    missing=sorted(t for t in REQUIRED|({'/perception/rule_detections'} if args.rules else set()) if not counts.get(t))
    if missing:raise ValueError('ORIGINAL_INPUT_TOPICS_MISSING:'+','.join(missing))
    profile=json.loads(args.runtime.read_text())
    if profile.get('schema')!='troy.policy-replay-profile.v1':raise ValueError('RUNTIME_PROFILE_SCHEMA')
    nodes=profile.get('nodes',{})
    for name in ('fusion_tracker','zone_manager','risk_evaluator','health_monitor','supervisor'):
        if type(nodes.get(name)) is not dict or nodes[name].get('use_sim_time') is not True:
            raise ValueError('EXPLICIT_NODE_PROFILE_REQUIRED:'+name)
    verified=profile.get('qualification')=='same_run_parameter_dump_and_launch_verified' and not base_only
    if verified:
        if not set(profile.get('bound_bag_sha256',[])) >= set(hashes.values()):
            raise ValueError('RUNTIME_EVIDENCE_NOT_BOUND_TO_BAG')
        witnesses=profile.get('same_run_evidence',[])
        if len(witnesses)<2:raise ValueError('PARAMETER_DUMP_AND_LAUNCH_EVIDENCE_REQUIRED')
        for entry in witnesses:
            p=(args.runtime.parent/entry['path']).resolve()
            if digest(p)!=entry['sha256']:raise ValueError('RUNTIME_EVIDENCE_HASH_MISMATCH')
    elif not args.allow_declared_profile:
        raise ValueError('ORIGINAL_RUNTIME_UNVERIFIED: use separate declared-profile output explicitly')
    source=args.source_root.resolve()
    version=subprocess.check_output(['git','rev-parse','HEAD'],cwd=source,text=True).strip()
    dirty=subprocess.check_output(['git','status','--porcelain','--untracked-files=no'],cwd=source,text=True).splitlines()
    code={str(p.relative_to(source)):digest(p) for folder in ('pp_tracking','pp_planning','pp_safety','pp_integration')
          for p in (source/'src'/folder/folder).glob('*.py')}
    return dict(files=[str(p) for p in files],bag_sha256=hashes,metadata_sha256=digest(metadata),
        capture_sha256=digest(args.capture),capture_head=capture.get('head'),
        model_sha256=capture.get('model_sha256',capture.get('detector_model_sha256')),
        runtime_profile_sha256=digest(args.runtime),original_runtime_verified=verified,
        original_rules_enabled=original_rules,rules_recomputed=args.rules,base_risk_only=base_only,
        source_root=str(source),source_head=version,source_tracked_changes=dirty,source_sha256=code,
        replay_driver_sha256=digest(Path(__file__)),
        runtime_profile=profile,
        inputs=sorted(INPUTS),required_topics=sorted(REQUIRED),metadata_topic_counts=counts,
        reused_recorded_detections=True,C3_inference_recomputed=False,
        recomputed=['Fusion','LiDAR Zone','HealthMonitor','Risk/rule_risk' if args.rules else 'Risk','Supervisor'],
        forbidden_input_topics=['/perception/objects','/planning/risk','/planning/speed_requests',
                                '/planning/zone_info','/control/target_speed','/sim/gt/*'],
        timing_scope='aligned CDR policy replay; excludes detector inference and original DDS arrival delays')


class PolicyReplay:
    def __init__(self,args,types):
        import rclpy
        import yaml
        from rclpy.parameter import Parameter
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
        from rosidl_runtime_py.utilities import get_message
        from diagnostic_msgs.msg import DiagnosticArray
        from pp_msgs.msg import ObjectArray,SpeedRequest,TargetSpeed,DrivingMode,SensorHealth
        from pp_tracking.partial_fusion import PartialObservationFusion
        from pp_integration.context import flat_ground
        from pp_planning.lidar_zone_trial import LidarZoneInfoManager
        from pp_planning.presentation_creep_risk import PresentationCreepRisk
        from pp_safety.health_node import HealthMonitor
        from pp_planning.supervisor_response_grace import ResponseGraceSupervisor
        from pp_planning.lidar_occluder_core import PROJECTION_BACKEND
        if PROJECTION_BACKEND!='native_verified':raise ValueError('NATIVE_PROJECTION_REQUIRED_FOR_MATCHED_PROFILE')
        self.rclpy=rclpy;rclpy.init(args=[])
        self.nodes=[];self.outputs={};self.statuses={};self.pubs={};self.classes={}
        self.executor=SingleThreadedExecutor()
        # Discover an empty domain before constructing any decision publisher.
        # A live bridge must never receive an offline Supervisor request.
        self.probe=rclpy.create_node('uncertain_policy_replay_probe');self.executor.add_node(self.probe)
        self.flush(1.)
        occupied=[t for t in INPUTS|{'/control/target_speed','/planning/speed_requests'} if self.probe.count_publishers(t)]
        if occupied:raise ValueError('REPLAY_DOMAIN_ALREADY_ACTIVE:'+','.join(sorted(occupied)))
        profile=json.loads(args.runtime.read_text())
        def kwargs(name):
            values=profile['nodes'][name].copy()
            if name=='risk_evaluator':values['zone_config']=str(args.source_root/'src/pp_bringup/config/zone_manager.yaml')
            if name=='risk_evaluator' and args.rules:values['rule_scenario']=str(args.scenario.resolve())
            return dict(parameter_overrides=[Parameter(k,value=v) for k,v in values.items()])
        self.nodes.append(PartialObservationFusion(**kwargs('fusion_tracker'),
            ground_provider=flat_ground(profile.get('ground_z',0.)),feet_provider=lambda e,d:None,
            scope='original_CDR_recorded_detections_policy_replay'))
        write(args.output/'runtime_started.json',dict(ROS_nodes_ran=True,raw_sensor_replay_started=False,
            nodes=[n.get_name() for n in self.nodes]))
        self.nodes.append(LidarZoneInfoManager(**kwargs('zone_manager')))
        risk=PresentationCreepRisk
        if args.rules:
            from pp_integration.rule_risk import make_class
            risk=make_class(risk)
        self.nodes.append(risk(**kwargs('risk_evaluator')))
        self.nodes.append(HealthMonitor(**kwargs('health_monitor')))
        self.nodes.append(ResponseGraceSupervisor(**kwargs('supervisor')))
        for node in self.nodes:self.executor.add_node(node)
        for topic,kind in types.items():
            if topic not in INPUTS:raise ValueError('NON_INPUT_TOPIC_REJECTED:'+topic)
            cls=get_message(kind);self.classes[topic]=cls
            qos=QoSProfile(depth=30,reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL if topic in CONSTANT else DurabilityPolicy.VOLATILE)
            self.pubs[topic]=self.probe.create_publisher(cls,topic,qos)
        for topic,cls in [('/perception/objects',ObjectArray),('/planning/speed_requests',SpeedRequest),
                ('/control/target_speed',TargetSpeed),('/system/mode',DrivingMode),('/system/health',SensorHealth)]:
            self.probe.create_subscription(cls,topic,lambda m,t=topic:
                self.outputs.setdefault((t,int(m.tick)),[]).append(m),30)
        for topic in ('/perception/fusion_status','/planning/risk_status','/planning/uncertainty_status',
                      '/planning/rule_status','/planning/occluder_status'):
            self.probe.create_subscription(DiagnosticArray,topic,lambda m,t=topic:self.status(m,t),30)
        self.flush(1.)
        if self.probe.count_publishers('/ego/state')!=1:raise ValueError('ISOLATED_ROS_DOMAIN_REQUIRED')
    def status(self,msg,topic):
        for status in msg.status:
            values={v.key:v.value for v in status.values}
            if 'tick' in values:
                self.statuses[(topic,int(values['tick']))]=dict(stamp_ns=ns(msg.header.stamp),
                    reason=status.message,values=values)
    def send(self,topic,data):
        from rclpy.serialization import deserialize_message
        self.pubs[topic].publish(deserialize_message(data,self.classes[topic]))
    def flush(self,seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:self.executor.spin_once(timeout_sec=.001)
    def close(self):
        if hasattr(self,'executor'):self.executor.shutdown()
        for node in [*getattr(self,'nodes',[]),*([self.probe] if hasattr(self,'probe') else [])]:node.destroy_node()
        if hasattr(self,'rclpy') and self.rclpy.ok():self.rclpy.shutdown()


def execute(args,out,plan):
    from rclpy.serialization import deserialize_message
    from pp_msgs.msg import EgoState
    db,counts,types=input_index(args,out,plan)
    missing=sorted(t for t in plan['required_topics'] if not counts.get(t))
    if missing:
        db.close();raise ValueError('ACTUAL_CDR_INPUTS_MISSING:'+','.join(missing))
    replay=None;rows=[];last_key=None;last_event_log=-1;published=set();started=time.monotonic()
    try:
        replay=PolicyReplay.__new__(PolicyReplay)
        replay.__init__(args,types)
        write(out/'runtime_started.json',dict(ROS_nodes_ran=True,raw_sensor_replay_started=False,
            nodes=[n.get_name() for n in replay.nodes]))
        ego_records=db.execute("select tick,stamp_ns,log_ns,data from inputs where topic='/ego/state' order by log_ns,id")
        for tick,stamp,log,data in ego_records:
            if args.through_tick is not None and tick>args.through_tick:break
            key=(tick,stamp)
            if last_key is not None and (tick<=last_key[0] or stamp<=last_key[1]):
                raise ValueError('NON_MONOTONIC_OR_DUPLICATE_ORIGINAL_EGO')
            last_key=key;ego=deserialize_message(data,EgoState)
            clocks=list(db.execute("select data from inputs where topic='/clock' and stamp_ns=?",(stamp,)))
            if len(clocks)!=1:raise ValueError('CLOCK_NOT_UNIQUE_AT_STAMP:'+str(stamp))
            replay.send('/clock',clocks[0][0]);replay.flush(.005)
            for topic in sorted(CONSTANT|{'/tf'}):
                # Preserve each recorded static/route update causally. Old route
                # messages must not be replayed again on every tick.
                for identity,cdr in db.execute('select id,data from inputs where topic=? and stamp_ns<=? order by stamp_ns,id',(topic,stamp)):
                    if identity not in published:replay.send(topic,cdr);published.add(identity)
            for topic in sorted(EVENTS):
                for cdr, in db.execute('select data from inputs where topic=? and log_ns>? and log_ns<=? order by log_ns,id',
                                       (topic,last_event_log,log)):replay.send(topic,cdr)
            last_event_log=log
            for topic in sorted(INPUTS-CONSTANT-EVENTS-{'/tf','/clock','/ego/state'}):
                values=list(db.execute('select data from inputs where topic=? and stamp_ns=? order by id',(topic,stamp)))
                # Deliberately preserve duplicate/conflicting source messages for the real adapters.
                for cdr, in values:replay.send(topic,cdr)
            replay.flush(.005)
            begin=time.monotonic();replay.send('/ego/state',data)
            if not rows:write(out/'runtime_started.json',dict(ROS_nodes_ran=True,raw_sensor_replay_started=True,
                nodes=[n.get_name() for n in replay.nodes]))
            while time.monotonic()-begin<1.1:
                replay.executor.spin_once(timeout_sec=.001)
                if replay.outputs.get(('/control/target_speed',tick)) and replay.nodes[2].done==key:break
            latency=(time.monotonic()-begin)*1000.;replay.flush(.005)
            def current(topic):
                return [m for m in replay.outputs.get((topic,tick),[]) if ns(m.header.stamp)==stamp]
            risk=[m for m in current('/planning/speed_requests') if m.source=='risk']
            target=current('/control/target_speed');health=current('/system/health');mode=current('/system/mode')
            def diagnostics(topic):
                v=replay.statuses.get((topic,tick),{})
                return v if v.get('stamp_ns')==stamp else {}
            row=dict(tick=tick,stamp_ns=stamp,ego_s=ego.route_s,ego_speed=ego.speed,
                evaluation_selected=args.evaluation_start_tick is not None and tick>=args.evaluation_start_tick,
                risk_count=len(risk),risk_speed=risk[-1].speed if risk else None,
                risk_emergency=risk[-1].emergency if risk else None,risk_reason=risk[-1].reason if risk else None,
                target_count=len(target),target_speed=target[-1].speed if target else None,
                target_emergency=target[-1].emergency if target else None,
                health_all_ok=bool(health and health[-1].ego_state_ok
                    and {s.name for s in health[-1].sensors}=={'camera_front','lidar_top'}
                    and all(s.ok for s in health[-1].sensors)),
                mode=[dict(mode=m.mode,reason=m.reason) for m in mode],
                fusion=diagnostics('/perception/fusion_status'),uncertainty=diagnostics('/planning/uncertainty_status'),
                rule=diagnostics('/planning/rule_status'),policy_latency_ms=latency)
            state=replay.nodes[2].core.pedestrians
            row['pedestrian_memory']=dict(held_ids=sorted(state.held),
                held_stop_points=dict(state.held),
                released_ids=list(getattr(state,'released_ids',())),
                release_evidence=getattr(state,'release_evidence',{}),
                identity_evidence=getattr(state,'identity_evidence',[]))
            row['objects']=[dict(track_id=o.track_id,confidence=o.confidence,num_points=o.num_points,
                age=o.age,position=[o.position.x,o.position.y,o.position.z],
                velocity=[o.velocity.x,o.velocity.y,o.velocity.z])
                for array in current('/perception/objects') for o in array.objects]
            rows.append(row)
            with (out/'ticks.jsonl').open('a') as f:f.write(json.dumps(row,allow_nan=False)+'\n')
            for store in (replay.outputs,replay.statuses):
                for old in list(store):
                    if old[1]<tick-2:del store[old]
    finally:
        db.close()
        if replay is not None:replay.close()
    changed=[p for p,h in plan['bag_sha256'].items() if digest(Path(p))!=h]
    if changed:raise ValueError('INPUT_CHANGED_DURING_REPLAY')
    selected=[r for r in rows if r['evaluation_selected']]
    permitted=[r for r in selected if r['risk_count']==1 and r['risk_speed']>0 and not r['risk_emergency']
               and r['target_count']==1 and r['target_speed']>0 and not r['target_emergency'] and r['health_all_ok']]
    missing=sum(r['risk_count']!=1 or r['target_count']!=1 for r in selected)
    longest=0.;first_zero=None
    for row in selected:
        if row['risk_count']==1 and row['risk_speed']==0:
            if first_zero is None:first_zero=row['stamp_ns']
            longest=max(longest,(row['stamp_ns']-first_zero)/1e9)
        else:first_zero=None
    with (out/'ticks.csv').open('w',newline='') as f:
        fields=['tick','stamp_ns','ego_s','ego_speed','evaluation_selected','risk_count','risk_speed','risk_emergency',
                'risk_reason','target_count','target_speed','target_emergency','health_all_ok','policy_latency_ms']
        writer=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');writer.writeheader();writer.writerows(rows)
    timing=stats([r['policy_latency_ms'] for r in selected])
    allowed={r['tick'] for r in permitted}
    stable_tail=stable_move_tail(selected,allowed)
    delay=(permitted[0]['stamp_ns']-selected[0]['stamp_ns'])/1e9 if permitted and selected else None
    # Evaluation gate only; these numbers never affect an online object policy.
    gate=bool(selected and permitted and stable_tail and delay<=5. and not missing and plan['original_runtime_verified'])
    return dict(status='offline_move_request_observed' if gate else 'offline_gate_not_met',
        ROS_nodes_ran=True,raw_sensor_replay_runs=1,ticks=len(rows),evaluation_ticks=len(selected),
        missing_or_duplicate_response_ticks=missing,missing_rate=missing/len(selected) if selected else None,
        safe_move_request_ticks=[r['tick'] for r in permitted],first_safe_move_request=permitted[0] if permitted else None,
        first_move_request_delay_after_evaluation_boundary_s=delay,final_1s_all_move_requests_safe=stable_tail,
        longest_continuous_zero_risk_request_s=longest,
        hold_reasons=dict(Counter(r['risk_reason'] for r in selected if r['risk_speed']==0)),
        fusion_reasons=dict(Counter(r['fusion'].get('reason','MISSING') for r in selected)),
        supervisor_modes=dict(Counter(m['reason'] for r in selected for m in r['mode'])),
        latency_ms=timing,p95_under_50ms=timing['p95']<50 if timing['p95'] is not None else None,
        original_inputs_unchanged=True,elapsed_wall_s=time.monotonic()-started,offline_delivery_gate=gate,
        CARLA_closed_loop_runs=0,actual_restart_within_5s=None,collision_pass=None,completion_pass=None)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('bag','capture','runtime','output'):p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--source-root',type=Path,default=ROOT)
    p.add_argument('--scenario',type=Path);p.add_argument('--rules',action='store_true')
    p.add_argument('--base-risk-only',action='store_true',help='Separate scope; cannot satisfy original rule-pipeline delivery gate')
    p.add_argument('--allow-declared-profile',action='store_true')
    p.add_argument('--preflight-only',action='store_true')
    p.add_argument('--keep-index',action='store_true',help='Keep large derived CDR index; never upload it to Git')
    p.add_argument('--input-index',type=Path,help='Read-only hash-bound index from a prior replay of this exact bag')
    p.add_argument('--evaluation-start-tick',type=int);p.add_argument('--through-tick',type=int)
    a=p.parse_args();a.source_root=a.source_root.resolve()
    if a.output.exists():raise ValueError('OUTPUT_EXISTS')
    target=a.output.resolve();parent=a.bag.resolve() if a.bag.is_dir() else a.bag.resolve().parent
    if target.is_relative_to(parent) or a.capture.resolve().is_relative_to(target) or a.runtime.resolve().is_relative_to(target):
        raise ValueError('OUTPUT_MUST_BE_SEPARATE_FROM_INPUTS')
    a.output.mkdir(parents=True);result=dict(ROS_nodes_ran=False,raw_sensor_replay_runs=0,
        CARLA_closed_loop_runs=0,offline_delivery_gate=False,scenario_passed=None)
    try:
        if a.rules and (a.scenario is None or not a.scenario.is_file()):raise ValueError('RULE_SCENARIO_REQUIRED')
        plan=preflight(a);write(a.output/'input_plan.json',plan)
        if a.preflight_only:result.update(status='preflight_complete_not_replayed')
        else:
            for folder in ('pp_tracking','pp_planning','pp_safety','pp_integration'):
                sys.path.insert(0,str(a.source_root/'src'/folder))
            if importlib.util.find_spec('rclpy') is None:raise ValueError('ROS2_HUMBLE_NOT_AVAILABLE')
            if os.environ.get('ROS_LOCALHOST_ONLY')!='1':raise ValueError('REPLAY_REQUIRES_ROS_LOCALHOST_ONLY_1')
            result.update(execute(a,a.output,plan))
    except Exception as error:
        result.update(status='blocked_or_failed',error=type(error).__name__+':'+str(error))
        marker=a.output/'runtime_started.json'
        if marker.exists():
            state=json.loads(marker.read_text());result['ROS_nodes_ran']=state['ROS_nodes_ran']
            result['raw_sensor_replay_runs']=int(state['raw_sensor_replay_started'])
    if not a.keep_index:
        (a.output/'input_index.sqlite').unlink(missing_ok=True)
    write(a.output/'summary.json',result)
    print(json.dumps(result,ensure_ascii=False,allow_nan=False))
    return 0 if result.get('offline_delivery_gate') else 2


if __name__=='__main__':raise SystemExit(main())
