#!/usr/bin/env python3
"""New ROS outputs from recorded sensors; optional recorded static context is explicit.

The clock can be derived from recorded ego stamps. Auxiliary route/zones/calibration
must come from a named real bag and pass route/TF consistency checks. No pixels,
point clouds, objects, old AEB outputs or GT are fabricated/fed to the decision nodes.
"""
import argparse,csv,json,math,subprocess,sys,time
from datetime import datetime,timezone
from collections import Counter
from copy import deepcopy
from pathlib import Path
import numpy as np
from replay_recorded_recovery import ROOT,Replay,records,source_files,digest,index_recording,ns
from replay_sensor_inputs import merge_sensor_bags,verified_sensor_context,capture_identity,visible_window

TOPICS={'/ego/state','/clock','/tf','/tf_static','/ego/lidar/points',
        '/ego/camera/front/camera_info','/ego/camera/front/image_raw',
        '/perception/detections','/planning/zone_info','/map/route','/map/zones'}
AUX={'/map/route','/map/zones','/tf_static','/ego/camera/front/camera_info'}
FIELDS=['bag','scenario','mode','tick','stamp_ns','ego_route_s','ego_speed','school_zone',
 'school_over_30_kmh','candidate_id','s_start','s_end','lateral_gap','stationary_confirmed',
 'candidates','zone_info_count','objects_count','objects_state','objects_message_counts',
 'fusion_status','occluder_status','ego_points_removed','aeb_status','raw_aeb_reason',
 'min_ttc','brake_hold_active','brake_hold_safe_count','brake_transition','brake_release_reason',
 'aeb_request_speeds','aeb_request_emergencies','aeb_braking','missing_frame_inputs','in_target_window',
 'objects_publish_state','objects_count_display']

def aux_context(path):
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    result={};files=source_files(path)
    for topic,kind,data,_ in records(files,AUX):
        if topic not in result:result[topic]=deserialize_message(data,get_message(kind))
        if len(result)==len(AUX):break
    return result,{str(p):digest(p) for p in files}

def tf_values(msg):
    return {(t.header.frame_id,t.child_frame_id):tuple(getattr(t.transform.translation,k) for k in ('x','y','z'))+
        tuple(getattr(t.transform.rotation,k) for k in ('x','y','z','w')) for t in msg.transforms}

def consistency(db,context,egos):
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage
    from pp_msgs.msg import EgoState
    from pp_planning.lidar_occluder_core import project_points
    proof={}
    row=db.execute("select data from inputs where topic='/tf_static' order by log_ns,id limit 1").fetchone()
    if row and '/tf_static' in context:
        actual=tf_values(deserialize_message(row[0],TFMessage));reference=tf_values(context['/tf_static'])
        for key,value in actual.items():
            if key in reference and not np.allclose(value,reference[key],rtol=0,atol=1e-6):
                raise ValueError('AUX_TF_MISMATCH:'+str(key))
        proof['static_TF_same_geometry']=True
    if '/map/route' in context:
        route=[(p.pose.position.x,p.pose.position.y) for p in context['/map/route'].poses]
        decoded=[deserialize_message(row[3],EgoState) for row in egos]
        xyz=[[e.pose.position.x,e.pose.position.y,e.pose.position.z] for e in decoded]
        along,lateral=project_points(route,xyz)
        error=max(abs(float(s)-e.route_s) for s,e in zip(along,decoded))
        proof.update(max_ego_route_s_error_m=error,max_ego_lateral_m=float(max(abs(lateral))),route_ego_ticks_checked=len(decoded))
        if error>.5:raise ValueError('AUX_ROUTE_MISMATCH:'+str(error))
    row=db.execute("select data from inputs where topic='/ego/camera/front/camera_info' order by log_ns,id limit 1").fetchone()
    if row and '/ego/camera/front/camera_info' in context:
        from sensor_msgs.msg import CameraInfo
        actual=deserialize_message(row[0],CameraInfo);reference=context['/ego/camera/front/camera_info']
        if any(getattr(actual,k)!=getattr(reference,k) for k in ('width','height','distortion_model')) or any(
                not np.allclose(getattr(actual,k),getattr(reference,k),rtol=0,atol=1e-6) for k in ('k','d','r','p')):
            raise ValueError('AUX_CAMERA_CALIBRATION_MISMATCH')
        proof['camera_calibration_same_geometry']=True
    return proof

def blank(args,ego):
    return dict(bag=args.source_label,scenario=args.scenario,mode=args.mode,tick=int(ego.tick),
        stamp_ns=ns(ego.header.stamp),ego_route_s=float(ego.route_s),ego_speed=float(ego.speed),
        candidate_id=None,s_start=None,s_end=None,lateral_gap=None,stationary_confirmed=None,
        candidates=[],zone_info_count=0,objects_count=None,objects_state='not_applicable' if args.mode=='lidar' else 'not_emitted',objects_message_counts=[],
        fusion_status=None,occluder_status=None,ego_points_removed=None,aeb_status=None,raw_aeb_reason=None,
        min_ttc=None,brake_hold_active=False,brake_hold_safe_count=0,brake_transition=None,brake_release_reason=None,
        aeb_request_speeds=[],aeb_request_emergencies=[],aeb_braking=None,missing_frame_inputs=[],
        in_target_window=(args.start_tick is None or ego.tick>=args.start_tick) and (args.end_tick is None or ego.tick<=args.end_tick))

def execute(args,out):
    from rclpy.serialization import deserialize_message,serialize_message
    from pp_msgs.msg import EgoState,ZoneInfo
    from rosgraph_msgs.msg import Clock
    files=source_files(args.bag);hashes={str(p):digest(p) for p in files}
    capture=capture_identity(args.capture_manifest,hashes) if args.capture_manifest else None
    visibility=None
    if args.visible_window:
        if args.start_tick is not None or args.end_tick is not None:raise ValueError('CHOOSE_VISIBLE_OR_EXPLICIT_WINDOW')
        args.start_tick,args.end_tick,visibility=visible_window(files)
    if capture and args.run_id and args.run_id!=capture['run_id']:raise ValueError('CAPTURE_RUN_ID_MISMATCH')
    db,counts,types=index_recording(files,TOPICS,out/'input_index.sqlite3')
    companion_hashes={};companion_reports=[]
    if args.sensor_bag:
        counts,types,companion_hashes,companion_reports=merge_sensor_bags(
            db,args.sensor_bag,hashes,out/'sensor_alignment.json')
    egos=list(db.execute("select log_ns,stamp_ns,tick,data from inputs where topic='/ego/state' order by log_ns,id"))
    if not egos:raise ValueError('EGO_NOT_RECORDED')
    if len({r[2] for r in egos})!=len(egos):raise ValueError('DUPLICATE_OR_MULTIPLE_SESSION_EGO')
    context,auxhash=(aux_context(args.context_bag) if args.context_bag else ({},{}))
    sensor_proof=None
    if args.sensor_evidence:
        verified,sensor_proof=verified_sensor_context(args.sensor_evidence,{**hashes,**companion_hashes},ROOT)
        context.update(verified)
    proof=consistency(db,context,egos) if context else {}
    metadata_only=args.mode=='aeb' and '/ego/camera/front/image_raw' not in counts
    required={'/ego/state','/ego/lidar/points','/tf_static'}
    required|={'/map/route','/map/zones'} if args.mode=='lidar' else {'/perception/detections','/planning/zone_info','/ego/camera/front/camera_info'}
    missing=sorted(required-set(counts)-set(context))
    if '/clock' not in counts and not args.clock_from_ego:missing.append('/clock (use --clock-from-ego explicitly)')
    if '/tf_static' not in counts and sensor_proof is None:
        missing.append('/tf_static from this recording or --sensor-evidence bound to this run')
    if metadata_only and '/ego/camera/front/camera_info' not in counts and not args.context_bag and sensor_proof is None:
        missing.append('recorded calibration context for metadata-only Fusion')
    input_types={k:v for k,v in types.items() if not (args.mode=='lidar' and k in ('/planning/zone_info','/perception/detections','/ego/camera/front/image_raw','/ego/camera/front/camera_info'))}
    for topic,msg in context.items():
        if topic in required and topic not in input_types:
            input_types[topic]={'/map/route':'nav_msgs/msg/Path','/map/zones':'pp_msgs/msg/ZoneMap',
                '/tf_static':'tf2_msgs/msg/TFMessage','/ego/camera/front/camera_info':'sensor_msgs/msg/CameraInfo'}[topic]
    if '/clock' not in counts:input_types['/clock']='rosgraph_msgs/msg/Clock'
    rows=[];replay=None;sent=set();old_hold=False;starts=[];releases=[]
    school_count=school_over=0
    csvfile=out/'ticks.csv'
    try:
        if not missing:replay=Replay(args.mode,input_types,metadata_only=metadata_only)
        with csvfile.open('w',newline='') as stream:
            writer=csv.DictWriter(stream,fieldnames=FIELDS,lineterminator='\n');writer.writeheader()
            for log,stamp,tick,packet in egos:
                ego=deserialize_message(packet,EgoState);row=blank(args,ego)
                z=db.execute("select data from inputs where topic='/planning/zone_info' and tick=? order by id limit 1",(tick,)).fetchone()
                zone=deserialize_message(z[0],ZoneInfo) if z else None
                school=bool(zone is not None and zone.zone_type==1)
                if zone is None and '/map/zones' in context:
                    school=any(v.type==1 and v.s_start<=ego.route_s<v.s_end for v in context['/map/zones'].zones)
                row.update(school_zone=school,school_over_30_kmh=school and abs(ego.speed)*3.6>30.)
                school_count+=int(school);school_over+=int(row['school_over_30_kmh'])
                if missing:
                    row.update(objects_state='not_run_missing_recorded_inputs',missing_frame_inputs=missing,
                        aeb_status='NOT_RUN' if args.mode=='aeb' else None,occluder_status='NOT_RUN' if args.mode=='lidar' else None)
                else:
                    # Retimed *constant* messages retain their recorded geometry. Pixel,
                    # pointcloud, detections, ego and dynamic TF bytes are never invented.
                    for topic,msg in context.items():
                        if topic not in required or topic in counts:continue
                        if topic in ('/map/route','/map/zones') and topic in sent:continue
                        m=deepcopy(msg)
                        if hasattr(m,'header'):m.header.stamp=deepcopy(ego.header.stamp)
                        replay.send(topic,serialize_message(m));sent.add(topic)
                    if args.clock_from_ego and '/clock' not in counts:
                        replay.send('/clock',serialize_message(Clock(clock=deepcopy(ego.header.stamp))))
                    for identity,topic,data in db.execute("select id,topic,data from inputs where topic in ('/tf_static','/map/route','/map/zones') and log_ns<=? order by log_ns,id",(log,)):
                        if identity not in sent and topic in replay.pubs:replay.send(topic,data);sent.add(identity)
                    clocks=list(db.execute("select data from inputs where topic='/clock' and stamp_ns=? order by id",(stamp,)))
                    if clocks:replay.send('/clock',clocks[-1][0])
                    replay.flush(.008)
                    packets=list(db.execute("select topic,tick,data from inputs where stamp_ns=? and topic not in ('/clock','/ego/state','/tf_static','/map/route','/map/zones') order by id",(stamp,)))
                    present=set()
                    for topic,mtick,data in packets:
                        if topic not in replay.pubs or (mtick is not None and mtick!=tick):continue
                        replay.send(topic,data);present.add(topic)
                    frame_required={'/ego/lidar/points'}|({'/perception/detections','/planning/zone_info'} if args.mode=='aeb' else set())
                    row['missing_frame_inputs']=sorted(frame_required-present)
                    replay.flush(.008);replay.send('/ego/state',packet)
                    end=time.monotonic()+1.1
                    terminal=('/planning/occluder_status',tick) if args.mode=='lidar' else ('/planning/aeb_status',tick)
                    while time.monotonic()<end:
                        replay.executor.spin_once(timeout_sec=.002)
                        if terminal in replay.statuses:
                            replay.flush(.008);break
                    infos=replay.outputs.get(('/planning/zone_info',tick),[])
                    objects=replay.outputs.get(('/perception/objects',tick),[])
                    requests=[m for m in replay.outputs.get(('/planning/speed_requests',tick),[]) if m.source=='aeb_baseline']
                    cs=replay.statuses.get(('/planning/occluder_status',tick),{})
                    fs=replay.statuses.get(('/perception/fusion_status',tick),{})
                    ab=replay.statuses.get(('/planning/aeb_status',tick),{})
                    candidates=json.loads(cs.get('candidates','[]'))
                    selected=next((c for c in candidates if 51.5<=c['s_start']<=52.5 and 57.5<=c['s_end']<=58.5),candidates[0] if candidates else {})
                    hold=ab.get('brake_hold_active')=='True';transition=ab.get('brake_hold_transition')
                    if hold and not old_hold:starts.append(dict(tick=tick,reason=transition))
                    if old_hold and not hold:
                        releases.append(dict(tick=tick,reason=transition,ego_speed=ego.speed,min_ttc=ab.get('brake_hold_min_ttc')))
                        row['brake_release_reason']=transition
                    old_hold=hold
                    row.update(candidate_id=selected.get('id'),s_start=selected.get('s_start'),s_end=selected.get('s_end'),lateral_gap=selected.get('lateral_gap'),stationary_confirmed=selected.get('stationary_confirmed'),
                        candidates=candidates,zone_info_count=len(infos),objects_count=len(objects[-1].objects) if objects else None,
                        objects_state=(('nonempty' if objects[-1].objects else 'empty') if objects else 'not_emitted') if args.mode=='aeb' else 'not_applicable',
                        objects_message_counts=[len(m.objects) for m in objects],fusion_status=fs.get('reason'),
                        occluder_status=cs.get('reason'),ego_points_removed=cs.get('ego_points_removed'),
                        aeb_status=ab.get('reason'),raw_aeb_reason=ab.get('raw_aeb_reason'),min_ttc=ab.get('brake_hold_min_ttc'),
                        brake_hold_active=hold,brake_hold_safe_count=ab.get('brake_hold_safe_count',0),brake_transition=transition,
                        aeb_request_speeds=[float(m.speed) for m in requests],aeb_request_emergencies=[m.emergency for m in requests],
                        aeb_braking=(len(requests)==1 and requests[0].speed==0. and requests[0].emergency) if requests else None)
                row['objects_publish_state']={'nonempty':'발행','empty':'빈 목록 발행','not_emitted':'미발행',
                    'not_applicable':'해당 없음','not_run_missing_recorded_inputs':'미실행'}[row['objects_state']]
                row['objects_count_display']='해당 없음' if row['objects_count'] is None else str(row['objects_count'])
                value={k:json.dumps(v,separators=(',',':')) if isinstance(v,(list,dict)) else v for k,v in row.items()}
                writer.writerow(value);stream.flush();rows.append(row)
                if len(rows)%100==0:print(f'REPLAY_PROGRESS {args.source_label} {len(rows)}/{len(egos)}',flush=True)
    finally:
        if replay is not None:replay.close()
        db.close()
    for p,h in {**hashes,**companion_hashes}.items():
        if digest(Path(p))!=h:raise ValueError('SOURCE_MUTATED:'+p)
    selected=[r for r in rows if r['in_target_window']];checks={};failed=[]
    if not missing:
        checks['all_target_frame_inputs_present']=all(not r['missing_frame_inputs'] for r in selected)
        if args.start_tick is not None and args.end_tick is not None:
            checks['target_tick_coverage']={r['tick'] for r in selected}==set(range(args.start_tick,args.end_tick+1))
        if args.mode=='aeb':
            checks['zero_empty_objects']=all(0 not in r['objects_message_counts'] for r in selected)
            checks['nonvacuous_objects']=any((r['objects_count'] or 0)>0 for r in selected)
            checks['TTC_braking_started']=any((r['raw_aeb_reason'] or '').startswith('AEB_TTC') for r in selected)
            checks['one_AEB_request_per_target_tick']=all(len(r['aeb_request_speeds'])==1 for r in selected)
            checks['hold_brake_never_leaks_free_speed']=all(r['aeb_request_speeds']==[0.] and all(r['aeb_request_emergencies']) for r in selected if r['brake_hold_active'])
            checks['withheld_after_TTC_keeps_braking']=all(r['brake_hold_active'] and r['aeb_request_speeds']==[0.] for r in selected if r['objects_state']=='not_emitted' and any(t['tick']<=r['tick'] for t in starts))
            checks['whole_recording_active_hold_always_brakes']=all(r['aeb_braking'] for r in rows if r['brake_hold_active'])
            def release_valid(release):
                if release['reason']=='STOPPED':return abs(release['ego_speed'])<.1
                if release['reason']!='SAFE_TTC_3':return False
                i=next(i for i,r in enumerate(rows) if r['tick']==release['tick']);streak=rows[max(0,i-2):i+1]
                return len(streak)==3 and all(r['tick']==release['tick']-2+n and
                    r['raw_aeb_reason']=='NO_TTC_TRIGGER' and r['min_ttc'] not in (None,'None','') and
                    math.isfinite(float(r['min_ttc'])) and float(r['min_ttc'])>1.5 and
                    int(r['brake_hold_safe_count'])==n+1 for n,r in enumerate(streak))
            checks['all_releases_have_valid_reason']=all(release_valid(r) for r in releases)
            if args.require_stop:
                stop=next((r for r in rows if starts and r['tick']>=starts[0]['tick'] and abs(r['ego_speed'])<.1),None)
                checks['measured_stop_recorded_after_TTC']=stop is not None
                checks['brakes_until_measured_stop']=bool(stop) and all(r['aeb_braking'] for r in rows
                    if starts[0]['tick']<=r['tick']<stop['tick']) and any(r['tick']==stop['tick'] and r['reason']=='STOPPED' for r in releases)
            failed=[r['tick'] for r in selected if 0 in r['objects_message_counts'] or not r['aeb_status'] or (r['brake_hold_active'] and r['aeb_request_speeds']!=[0.])]
            failed+= [r['tick'] for r in rows if r['brake_hold_active'] and not r['aeb_braking']]
            failed+= [r['tick'] for r in releases if not release_valid(r)]
            if args.require_stop and stop:
                failed+=[r['tick'] for r in rows if starts[0]['tick']<=r['tick']<stop['tick'] and not r['aeb_braking']]
            failed=sorted(set(failed))
        else:
            identity=None;tracked=[]
            for row in selected:
                if identity is None:
                    c=next((c for c in row['candidates'] if c['stationary_confirmed'] and abs(c['s_start']-52)<=.5 and abs(c['s_end']-58)<=.5 and .2<=c['lateral_gap']<=.5),None)
                    if c:identity=c['id']
                if identity is not None:
                    c=next((c for c in row['candidates'] if c['id']==identity),None);tracked.append((row['tick'],c))
            checks['confirmed_target_van_found']=identity is not None
            checks['same_id_and_s_interval_until_end']=bool(tracked) and all(c and abs(c['s_start']-52)<=.5 and abs(c['s_end']-58)<=.5 and c['stationary_confirmed'] for _,c in tracked)
            checks['lateral_gap_point2_to_point5_until_end']=bool(tracked) and all(c and .2<=c['lateral_gap']<=.5 for _,c in tracked)
            checks['new_ZoneInfo_every_tick']=all(r['zone_info_count']==1 for r in selected)
            failed=[t for t,c in tracked if not c or not (c['stationary_confirmed'] and .2<=c['lateral_gap']<=.5 and abs(c['s_start']-52)<=.5 and abs(c['s_end']-58)<=.5)]
    if not args.keep_index:(out/'input_index.sqlite3').unlink(missing_ok=True)
    return dict(status='inconclusive' if missing else 'passed' if all(checks.values()) else 'failed',
        bag=args.source_label,scenario=args.scenario,mode=args.mode,checks=checks,
        failed_checks=[k for k,v in checks.items() if not v],failed_ticks=failed,blocked_by=missing,
        source_files_sha256=hashes,companion_sensor_files_sha256=companion_hashes,companion_alignment=companion_reports,
        verified_sensor_context=sensor_proof,auxiliary_context_sha256=auxhash,auxiliary_context_consistency=proof,
        recording_identity=dict(run_id=capture['run_id'] if capture else args.run_id or args.source_label,
            first_recorded_ego_log_time_utc=datetime.fromtimestamp(egos[0][0]/1e9,timezone.utc).isoformat(),
            last_recorded_ego_log_time_utc=datetime.fromtimestamp(egos[-1][0]/1e9,timezone.utc).isoformat(),
            recorded_code_commit=capture if capture else 'unknown unless supplied by verified capture metadata',
            inspected_tick_window=[args.start_tick,args.end_tick]),
        visibility_evaluation=visibility,
        primary_topics=counts,primary_CDR_preserved=True,derived_clock='recorded ego.header.stamp' if args.clock_from_ego and '/clock' not in counts else None,
        auxiliary_constant_topics=[t for t in context if t in required and t not in counts],metadata_only_fusion=metadata_only,
        image_pixels_created=False,GT_inputs_used=False,old_decision_outputs_used_as_new=False,
        ROS_nodes_ran=not missing,total_ego_ticks=len(rows),target_ticks=len(selected),
        withheld_target_ticks=[r['tick'] for r in selected if r['objects_state']=='not_emitted'],empty_objects_target_ticks=[r['tick'] for r in selected if 0 in r['objects_message_counts']],
        brake_start_ticks=starts,brake_release_ticks=releases,
        first_emergency_brake=next((dict(tick=r['tick'],stamp_ns=r['stamp_ns'],reason=r['aeb_status']) for r in rows if r['aeb_braking']),None),
        school_zone_recorded_ticks=school_count,school_zone_over_30_kmh_ticks=school_over,
        school_metric='recorded ego motion, not counterfactual patched vehicle motion',
        ticks_csv=str(csvfile),closed_loop_or_collision_avoidance_validated=False)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--bag',type=Path,required=True);p.add_argument('--mode',choices=['lidar','aeb'],required=True)
    p.add_argument('--source-label',required=True);p.add_argument('--scenario',required=True)
    p.add_argument('--context-bag',type=Path);p.add_argument('--clock-from-ego',action='store_true')
    p.add_argument('--sensor-bag',type=Path,action='append',default=[],help='Same-run full/split sensor bag; requires identical ego witnesses')
    p.add_argument('--sensor-evidence',type=Path,help='Bound same-run evidence and parameter dump for static TF/calibration')
    p.add_argument('--run-id');p.add_argument('--require-stop',action='store_true',help='Also require recorded stop and braking through that stop')
    p.add_argument('--capture-manifest',type=Path,help='New recording ID/time/version bound to primary MCAP hashes')
    p.add_argument('--visible-window',action='store_true',help='Select first-to-last visible tick of the recorded single walker for evaluation only')
    p.add_argument('--start-tick',type=int);p.add_argument('--end-tick',type=int)
    p.add_argument('--keep-index',action='store_true');p.add_argument('--output-root',type=Path,required=True)
    a=p.parse_args();out=a.output_root.expanduser().resolve();out.mkdir(parents=True,exist_ok=True)
    if (out/'summary.json').exists():raise SystemExit('OUTPUT_EXISTS: choose a new run directory')
    try:r=execute(a,out)
    except Exception as e:r=dict(status='inconclusive',error=type(e).__name__+':'+str(e),ROS_nodes_ran=False)
    r.update(command=sys.argv,source_base_commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        control_reference='c322bd0b8e2c7f63d6dfd0a8f10bc9d1902b1c54',trial_reference='490797adc00d41da5b64b7ca03b48ee6fe35d556',
        trial_options={'p0_trial':True,'response_grace':True,'integration_recovery':True},scope='real recorded sensor inputs; declared auxiliary static context; individual ROS nodes, not full Supervisor/CARLA',
        source_sha256={str(f.relative_to(ROOT)):digest(f) for folder in ['src/pp_planning/pp_planning','src/pp_tracking/pp_tracking','src/pp_safety/pp_safety'] for f in (ROOT/folder).glob('*.py')})
    (out/'summary.json').write_text(json.dumps(r,ensure_ascii=False,indent=2)+'\n')
    print('REPLAY_RESULT='+str(out/'summary.json')+' '+r['status'],flush=True)
    return 0 if r['status']=='passed' else 1 if r['status']=='failed' else 2
if __name__=='__main__':raise SystemExit(main())
