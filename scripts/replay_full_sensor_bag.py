#!/usr/bin/env python3
"""Replay self-contained real sensor bags into mapped fe5c7f7 (ff70033) decision baseline.

Replay is header-synchronized, one ego frame at a time. Original CDR/clock values
are preserved; original DDS arrival delays and counterfactual CARLA motion are not.
No recorded objects, AEB/risk diagnostics or control outputs are node inputs.
"""
import argparse,csv,inspect,json,math,subprocess,sys,time
from collections import Counter
from pathlib import Path
from replay_recorded_recovery import ROOT,Replay,digest,index_recording,source_files,ns

DECISION='ff7003319c189e13d9430897b4e5b4caebbd573a'
BASE={'/clock','/tf','/tf_static','/ego/state','/ego/lidar/points'}
CONSTANT={'/tf_static','/map/route','/map/zones'}
INPUTS={'lidar':BASE|{'/map/route','/map/zones'},
        'aeb':BASE|{'/ego/camera/front/image_raw','/ego/camera/front/camera_info',
                    '/perception/detections','/planning/zone_info'}}
FIELDS=['bag','scenario','tick','stamp_ns','ego_s','ego_speed','school_zone','over_30_kmh',
 'candidate_id','s_start','s_end','lateral_gap','stationary_confirmed','candidates',
 'occluder_status','ego_points_removed','zone_info_messages',
 'objects_count','objects_publish_state','objects_count_display','objects_message_counts','fusion_status',
 'aeb_response_missing','aeb_response_count','aeb_braking','aeb_reason','raw_aeb_reason','ttc',
 'brake_hold_active','safe_ttc_streak','brake_transition','aeb_request_speeds','aeb_emergencies',
 'input_barrier_ready','missing_frame_inputs','zone_source','processing_ms','publish_latency_ms',
 'response_wait_ms','reused_confirmed','unknown_stop','zone_occlusions','thread_cpu_ms','wall_minus_thread_cpu_ms']


def decision_hashes(working_tree=False):
    import hashlib
    expected={}
    if working_tree:
        return {str(p.relative_to(ROOT)):digest(p) for folder in ('pp_planning','pp_tracking','pp_safety')
                for p in (ROOT/'src'/folder/folder).rglob('*') if p.is_file() and p.suffix in ('.py','.c','.h')}
    for folder in ['pp_planning','pp_tracking','pp_safety']:
        prefix='src/'+folder+'/'+folder
        paths=subprocess.check_output(['git','ls-tree','-r','--name-only',DECISION,'--',prefix],cwd=ROOT,text=True).splitlines()
        for rel in paths:
            if not rel.endswith('.py'):continue
            raw=subprocess.check_output(['git','show',DECISION+':'+rel],cwd=ROOT)
            h=hashlib.sha256(raw).hexdigest()
            actual=digest(ROOT/rel)
            if not working_tree and actual!=h:raise ValueError('DECISION_SOURCE_DIFFERS_FROM_PIN:'+rel)
            expected[rel]=actual
    native=ROOT/'src/pp_planning/pp_planning/_lidar_projection.c'
    if working_tree and native.exists():expected[str(native.relative_to(ROOT))]=digest(native)
    return expected


def summarize_zone(rows):
    geometry=summarize_lidar(rows)
    timings=[r['processing_ms'] for r in rows if r['processing_ms'] is not None]
    delays=[r['publish_latency_ms'] for r in rows if r['publish_latency_ms'] is not None]
    def stats(values):
        import numpy as np
        return dict(count=len(values),maximum_ms=max(values) if values else None,
            p95_ms=float(np.percentile(values,95)) if values else None,
            over_50ms=sum(v>50. for v in values))
    missing=[r['tick'] for r in rows if not r['zone_info_messages']]
    duplicates=[r['tick'] for r in rows if r['zone_info_messages']>1]
    checks=dict(zone_every_tick_once=not missing and not duplicates,
        all_publications_measured=len(delays)==len(rows),publish_target_50ms=bool(delays) and max(delays)<=50.,
        processing_target_50ms=bool(timings) and max(timings)<=50.,
        confirmed_candidate_observed=geometry['checks']['target_confirmed'],
        confirmed_geometry_stable_in_recorded_range=geometry['checks']['stable_confirmed_id_s_and_gap_through_s61'],
        no_reused_candidate_marked_cleared=all(not c['cleared'] for r in rows if r['reused_confirmed'] for c in r['zone_occlusions']))
    return dict(checks=checks,candidate_id=geometry['candidate_id'],geometry=geometry,
        geometry_scope='Observed route only; complete_passing_segment is separately reported',
        zone_publication_count=sum(r['zone_info_messages'] for r in rows),input_tick_count=len(rows),
        missing_zone_ticks=missing,duplicate_zone_ticks=duplicates,
        processing=stats(timings),publish_latency=stats(delays),
        processing_thread_cpu=stats([r['thread_cpu_ms'] for r in rows if r.get('thread_cpu_ms') is not None]),
        processing_wall_minus_thread_cpu=stats([r['wall_minus_thread_cpu_ms'] for r in rows if r.get('wall_minus_thread_cpu_ms') is not None]),
        processing_over_50ms_ticks=[r['tick'] for r in rows if r['processing_ms'] is not None and r['processing_ms']>50.],
        reused_confirmed_ticks=[r['tick'] for r in rows if r['reused_confirmed']],
        unknown_stop_ticks=[r['tick'] for r in rows if r['unknown_stop']],
        ticks_without_own_calculation=[r['tick'] for r in rows if r['processing_ms'] is None])


def summarize_stopped_hold(rows,end_tick):
    report=summarize_aeb(rows,end_tick)
    start=report['first_TTC']['tick'] if report['first_TTC'] else None
    selected=[r for r in rows if start is not None and start<=r['tick']<=end_tick]
    missing=[r['tick'] for r in selected if r['aeb_response_count']!=1]
    bad_hold=[r['tick'] for r in selected if r['brake_hold_active'] and not r['aeb_braking']]
    report['checks']=dict(TTC_trigger_observed=start is not None,measured_stop_observed=report['first_measured_stop'] is not None,
        every_AEB_response_once=bool(selected) and not missing,
        complete_end_coverage=bool(selected) and [r['tick'] for r in selected]==list(range(start,end_tick+1)),
        active_hold_always_zero_emergency=not bad_hold,
        releases_only_on_three_safe_TTC=all(e['reason']=='SAFE_TTC_3' for e in report['release_events']))
    report['stopped_hold_window']=dict(start_tick=start,end_tick=end_tick,ticks=len(selected),
        missing_response_ticks=missing,invalid_active_hold_ticks=bad_hold,
        actual_empty_objects_ticks=[r['tick'] for r in selected if 0 in r['objects_message_counts']],
        withheld_objects_ticks=[r['tick'] for r in selected if r['objects_publish_state']=='미발행'],
        stopped_hold_ticks=[r['tick'] for r in selected if (r['aeb_reason'] or '').startswith('AEB_STOPPED_HOLD')])
    return report


def latest_status(replay,topic,tick,stamp):
    records=replay.status_history.get((topic,tick),[])
    return next((r['values'] for r in reversed(records) if r['stamp_ns']==stamp),{})


def source_ready(replay,mode,tick,stamp):
    from rclpy.time import Time
    node=replay.nodes[0]
    if node.get_clock().now().nanoseconds!=stamp:return False
    at=Time(nanoseconds=stamp)
    if not node.buffer.can_transform('base_link','lidar_top',at):return False
    if mode=='lidar':return stamp in node.clouds and node.map_msg is not None and node.route_msg is not None
    if not node.buffer.can_transform('camera_front_optical','base_link',at):return False
    return all((tick if name=='detections' else stamp) in values for name,values in node.caches.items())


def summarize_lidar(rows):
    target=None;first=None
    for r in rows:
        c=next((c for c in r['candidates'] if c['stationary_confirmed'] and abs(c['s_start']-52)<=1.),None)
        if c:target=c['id'];first=r['tick'];break
    checked=[r for r in rows if first is not None and r['tick']>=first and r['ego_s']<=61.]
    side=[r for r in rows if 52.7<=r['ego_s']<=61.]
    def candidate(r):return next((c for c in r['candidates'] if c['id']==target),None)
    failures=[]
    for r in checked:
        c=candidate(r)
        if not c or not c['stationary_confirmed'] or c['s_start']!=52. or c['s_end']!=58. or not .2<=c['lateral_gap']<=.5:
            failures.append(dict(tick=r['tick'],stamp_ns=r['stamp_ns'],ego_s=r['ego_s'],candidate=c,reason=r['occluder_status']))
    side_zero=[r['tick'] for r in side if (candidate(r) or {}).get('lateral_gap')==0.]
    side_missing=[r['tick'] for r in side if candidate(r) is None]
    values=[candidate(r) for r in checked if candidate(r)]
    retirement=next((r for r in rows if first is not None and r['tick']>first and r['ego_s']>61. and candidate(r) is None),None)
    checks=dict(target_confirmed=target is not None,confirmed_before_passing=bool(first is not None and side and first<=side[0]['tick']),
        complete_passing_segment=bool(side and max(r['ego_s'] for r in rows)>61.),
        stable_confirmed_id_s_and_gap_through_s61=bool(checked) and not failures,
        zero_gap_ticks_in_passing_segment=len(side_zero)==0 and bool(side),
        no_missing_candidate_in_passing_segment=not side_missing and bool(side),
        zone_info_one_per_tick=all(r['zone_info_messages']==1 for r in rows))
    return dict(checks=checks,candidate_id=target,confirmed_tick=first,checked_ticks=[checked[0]['tick'],checked[-1]['tick']] if checked else None,
        checked_ego_s=[checked[0]['ego_s'],checked[-1]['ego_s']] if checked else None,
        passing_ticks=[side[0]['tick'],side[-1]['tick']] if side else None,passing_ego_s=[side[0]['ego_s'],side[-1]['ego_s']] if side else None,
        passing_zero_gap_ticks=side_zero,passing_missing_candidate_ticks=side_missing,
        s_start_range=[min(c['s_start'] for c in values),max(c['s_start'] for c in values)] if values else None,
        s_end_range=[min(c['s_end'] for c in values),max(c['s_end'] for c in values)] if values else None,
        gap_range=[min(c['lateral_gap'] for c in values),max(c['lateral_gap'] for c in values)] if values else None,
        normal_post_pass_retirement=dict(tick=retirement['tick'],ego_s=retirement['ego_s']) if retirement else None,
        first_failure=failures[0] if failures else None,failures=failures)


def summarize_aeb(rows,end_tick):
    first_ttc=next((r for r in rows if (r['raw_aeb_reason'] or '').startswith('AEB_TTC')),None)
    stop=next((r for r in rows if first_ttc and r['tick']>=first_ttc['tick'] and abs(r['ego_speed'])<.1),None)
    first_brake=next((r for r in rows if r['aeb_braking']),None)
    releases=[];active=False
    for r in rows:
        if active and not r['brake_hold_active']:releases.append(dict(tick=r['tick'],stamp_ns=r['stamp_ns'],ego_speed=r['ego_speed'],reason=r['brake_transition'],ttc=r['ttc']))
        active=r['brake_hold_active']
    def window(end):
        selected=[r for r in rows if first_ttc and end is not None and first_ttc['tick']<=r['tick']<=end]
        bad=[dict(tick=r['tick'],stamp_ns=r['stamp_ns'],ego_speed=r['ego_speed'],objects_count=r['objects_count'],
            fusion_status=r['fusion_status'],aeb_response_missing=r['aeb_response_missing'],aeb_braking=r['aeb_braking'],aeb_reason=r['aeb_reason'])
            for r in selected if 0 in r['objects_message_counts'] or r['aeb_response_count']!=1 or not r['aeb_braking']]
        return dict(start_tick=first_ttc['tick'] if first_ttc else None,end_tick=end,ticks=len(selected),
            contiguous=bool(selected) and [r['tick'] for r in selected]==list(range(first_ttc['tick'],end+1)),
            empty_objects_ticks=[r['tick'] for r in selected if 0 in r['objects_message_counts']],
            withheld_objects_ticks=[r['tick'] for r in selected if r['objects_publish_state']=='미발행'],
            missing_aeb_response_ticks=[r['tick'] for r in selected if r['aeb_response_missing']],
            invalid_aeb_response_multiplicity_ticks=[r['tick'] for r in selected if r['aeb_response_count']!=1],
            nonbraking_ticks=[r['tick'] for r in selected if not r['aeb_braking']],
            first_failure=bad[0] if bad else None,failures=bad,
            passed=bool(selected) and len(selected)==end-first_ttc['tick']+1 and not bad)
    stopped=window(stop['tick'] if stop else None);extended=window(end_tick)
    checks=dict(TTC_trigger_observed=first_ttc is not None,measured_stop_observed=stop is not None,
        first_TTC_through_stop=stopped['passed'],first_TTC_through_requested_tick=extended['passed'])
    return dict(checks=checks,first_emergency_brake={k:first_brake[k] for k in ['tick','stamp_ns','ego_speed','aeb_reason']} if first_brake else None,
        first_TTC={k:first_ttc[k] for k in ['tick','stamp_ns','ego_speed','ttc']} if first_ttc else None,
        first_measured_stop={k:stop[k] for k in ['tick','stamp_ns','ego_speed','ego_s','aeb_braking','aeb_reason']} if stop else None,
        release_events=releases,through_stop=stopped,through_requested_tick=extended)


def run(args,out):
    from rclpy.serialization import deserialize_message
    from pp_msgs.msg import EgoState,ZoneInfo
    from tf2_msgs.msg import TFMessage
    from pp_msgs.msg import ZoneMap
    expected=decision_hashes(args.working_tree);files=source_files(args.bag);source_hashes={str(p):digest(p) for p in files}
    db,counts,types=index_recording(files,INPUTS[args.mode],out/'input_index.sqlite3')
    missing=sorted(INPUTS[args.mode]-set(counts))
    if missing:raise ValueError('SELF_CONTAINED_INPUTS_MISSING:'+','.join(missing))
    egos=list(db.execute("select log_ns,stamp_ns,tick,data from inputs where topic='/ego/state' order by log_ns,id"))
    if len({e[2] for e in egos})!=len(egos):raise ValueError('MULTIPLE_OR_DUPLICATE_EGO_SESSION')
    stamps={e[1] for e in egos};unmatched={t:n for t,n in db.execute(
        "select topic,count(*) from inputs where topic not in ('/tf_static','/map/route','/map/zones') and stamp_ns not in (select stamp_ns from inputs where topic='/ego/state') group by topic")}
    if set(unmatched)-{'/clock'}:raise ValueError('DYNAMIC_MESSAGES_WITHOUT_EGO_FRAME:'+json.dumps(unmatched))
    extra_clocks=list(db.execute("select stamp_ns,data from inputs where topic='/clock' and stamp_ns not in (select stamp_ns from inputs where topic='/ego/state') order by stamp_ns,id"))
    if any(egos[0][1]<s<egos[-1][1] for s,b in extra_clocks):raise ValueError('UNMATCHED_CLOCK_INSIDE_EGO_RANGE')
    constants=list(db.execute("select topic,stamp_ns,data from inputs where topic in ('/tf_static','/map/route','/map/zones') order by id"))
    static_edges=set()
    for topic,stamp,data in constants:
        if topic=='/tf_static':static_edges.update((t.header.frame_id,t.child_frame_id) for t in deserialize_message(data,TFMessage).transforms)
    required_edges={('base_link','lidar_top')}|({('base_link','camera_front'),('camera_front','camera_front_optical')} if args.mode=='aeb' else set())
    if not required_edges<=static_edges:raise ValueError('INCOMPLETE_OWN_STATIC_TF_GRAPH')
    replay=Replay(args.mode,types,metadata_only=False,positive_clearance=getattr(args,'positive_clearance',False));sent=Counter();frame_info=[]
    try:
        for s,data in extra_clocks:
            if s<=egos[0][1]:replay.send('/clock',data);sent['/clock']+=1
        for topic,stamp,data in constants:replay.send(topic,data);sent[topic]+=1
        replay.flush(.03)
        input_period=getattr(args,'input_period_ms',0.)/1000.
        drain=getattr(args,'post_publish_drain_ms',25.)
        if not math.isfinite(drain) or not 0<=drain<=1000:raise ValueError('INVALID_DRAIN_PERIOD')
        if not math.isfinite(input_period) or not 0<=input_period<=1.:raise ValueError('INVALID_INPUT_PERIOD')
        last_input_wall=None;input_intervals=[]
        for log,stamp,tick,data in egos:
            if last_input_wall is not None:
                remaining=input_period-(time.monotonic()-last_input_wall)
                if remaining>0:time.sleep(remaining)
                input_intervals.append((time.monotonic()-last_input_wall)*1000.)
            last_input_wall=time.monotonic()
            ego=deserialize_message(data,EgoState)
            packets=list(db.execute("select topic,data from inputs where stamp_ns=? and topic not in ('/ego/state','/tf_static','/map/route','/map/zones') order by id",(stamp,)))
            for topic,packet in packets:
                if topic=='/clock':replay.send(topic,packet);sent[topic]+=1
            replay.flush(.005)
            present=set()
            for topic,packet in packets:
                if topic not in ('/clock','/planning/zone_info'):replay.send(topic,packet);sent[topic]+=1;present.add(topic)
            deadline=time.monotonic()+1.0
            while time.monotonic()<deadline and not source_ready(replay,args.mode,tick,stamp):replay.executor.spin_once(timeout_sec=.001)
            ready=source_ready(replay,args.mode,tick,stamp)
            for topic,packet in packets:
                if topic=='/planning/zone_info':replay.send(topic,packet);sent[topic]+=1;present.add(topic)
            replay.flush(.003);ego_sent=time.monotonic();replay.send('/ego/state',data);sent['/ego/state']+=1
            terminal='/planning/occluder_status' if args.mode=='lidar' else '/planning/aeb_status'
            deadline=time.monotonic()+1.0
            while time.monotonic()<deadline:
                replay.executor.spin_once(timeout_sec=.002)
                if latest_status(replay,terminal,tick,stamp):break
            response_wait_ms=(time.monotonic()-ego_sent)*1000.
            replay.flush(getattr(args,'post_publish_drain_ms',25.)/1000.)
            required=INPUTS[args.mode]-CONSTANT-{'/ego/state','/clock'}
            has_clock=any(t=='/clock' for t,b in packets)
            missing_frame=sorted((required-present)|({'/clock'} if not has_clock else set()))
            school=False
            if args.mode=='aeb':
                zone=next((deserialize_message(p,ZoneInfo) for t,p in packets if t=='/planning/zone_info'),None);school=bool(zone and zone.zone_type==1)
            else:
                zones=next(deserialize_message(p,ZoneMap) for t,s,p in constants if t=='/map/zones')
                school=any(z.type==1 and z.s_start<=ego.route_s<z.s_end for z in zones.zones)
            frame_info.append((ego,ready,missing_frame,school,response_wait_ms))
            if len(frame_info)%100==0:print('FULL_SENSOR_PROGRESS',args.mode,len(frame_info),len(egos),flush=True)
        for s,data in extra_clocks:
            if s>egos[-1][1]:replay.send('/clock',data);sent['/clock']+=1
        replay.flush(.2)
        rows=[]
        for ego,ready,missing_frame,school,response_wait_ms in frame_info:
            tick=int(ego.tick);stamp=ns(ego.header.stamp)
            objects=[m for m in replay.outputs.get(('/perception/objects',tick),[]) if ns(m.header.stamp)==stamp]
            requests=[m for m in replay.outputs.get(('/planning/speed_requests',tick),[]) if ns(m.header.stamp)==stamp and m.source=='aeb_baseline']
            infos=[m for m in replay.outputs.get(('/planning/zone_info',tick),[]) if ns(m.header.stamp)==stamp]
            oc=latest_status(replay,'/planning/occluder_status',tick,stamp);fu=latest_status(replay,'/perception/fusion_status',tick,stamp);ab=latest_status(replay,'/planning/aeb_status',tick,stamp)
            cs=json.loads(oc.get('candidates','[]'));c=cs[0] if cs else {}
            count=len(objects[-1].objects) if objects else None
            state='해당 없음' if args.mode=='lidar' else '미발행' if not objects else '빈 목록 발행' if count==0 else '발행'
            ttc=ab.get('brake_hold_min_ttc');ttc=None if ttc in (None,'None','') else float(ttc)
            rows.append(dict(bag=args.bag.name,scenario='S3' if args.mode=='lidar' else 'S2_14m_AEB',tick=tick,stamp_ns=stamp,ego_s=float(ego.route_s),ego_speed=float(ego.speed),
                school_zone=school,over_30_kmh=bool(school and abs(ego.speed)*3.6>30.),candidate_id=c.get('id'),s_start=c.get('s_start'),s_end=c.get('s_end'),lateral_gap=c.get('lateral_gap'),stationary_confirmed=c.get('stationary_confirmed'),candidates=cs,
                occluder_status=oc.get('reason'),ego_points_removed=oc.get('ego_points_removed'),zone_info_messages=len(infos),
                objects_count=count,objects_publish_state=state,objects_count_display='해당 없음' if count is None else str(count),objects_message_counts=[len(m.objects) for m in objects],fusion_status=fu.get('reason'),
                aeb_response_missing=(not requests) if args.mode=='aeb' else None,aeb_response_count=len(requests),aeb_braking=bool(len(requests)==1 and requests[0].speed==0. and requests[0].emergency),
                aeb_reason=ab.get('reason'),raw_aeb_reason=ab.get('raw_aeb_reason'),ttc=ttc,brake_hold_active=ab.get('brake_hold_active')=='True',safe_ttc_streak=int(ab.get('brake_hold_safe_count',0)),brake_transition=ab.get('brake_hold_transition'),
                aeb_request_speeds=[float(m.speed) for m in requests],aeb_emergencies=[m.emergency for m in requests],input_barrier_ready=ready,missing_frame_inputs=missing_frame,
                zone_source=oc.get('zone_source'),processing_ms=float(oc['processing_ms']) if oc.get('processing_ms') not in (None,'None') else None,
                publish_latency_ms=float(oc['publish_latency_ms']) if oc.get('publish_latency_ms') not in (None,'None') else response_wait_ms if infos else None,
                thread_cpu_ms=float(oc['thread_cpu_ms']) if oc.get('thread_cpu_ms') not in (None,'None') else None,
                wall_minus_thread_cpu_ms=float(oc['wall_minus_thread_cpu_ms']) if oc.get('wall_minus_thread_cpu_ms') not in (None,'None') else None,
                response_wait_ms=response_wait_ms,reused_confirmed=oc.get('reused_confirmed')=='True',unknown_stop=oc.get('unknown_stop')=='True',
                zone_occlusions=[dict(id=c.obstacle_id,s_start=c.s_start,s_end=c.s_end,lateral_gap=c.lateral_gap,cleared=c.cleared) for m in infos for c in m.occlusions]))
        end=args.through_tick if args.through_tick is not None else rows[-1]['tick']
        report=((summarize_zone(rows) if args.zone_deadline else summarize_lidar(rows)) if args.mode=='lidar' else
                (summarize_stopped_hold(rows,end) if args.stopped_hold_audit else summarize_aeb(rows,end)))
        if args.mode=='lidar':
            for r in rows:
                target=next((c for c in r['candidates'] if c['id']==report['candidate_id']),{})
                for key in ['s_start','s_end','lateral_gap','stationary_confirmed']:r[key]=target.get(key)
                r['candidate_id']=target.get('id')
        with (out/'ticks.csv').open('w',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=FIELDS,lineterminator='\n');writer.writeheader()
            for r in rows:writer.writerow({k:json.dumps(v,separators=(',',':')) if isinstance(v,(list,dict)) else v for k,v in r.items()})
        report['checks'].update(all_recorded_input_CDR_replayed=dict(sent)==counts,
            all_frame_inputs_present=all(not r['missing_frame_inputs'] for r in rows),all_input_barriers_ready=all(r['input_barrier_ready'] for r in rows))
        imported={}
        for name,module in list(sys.modules.items()):
            if name.startswith(('pp_planning.','pp_tracking.','pp_safety.')) and getattr(module,'__file__',None):
                p=Path(module.__file__).resolve()
                if not p.is_relative_to(ROOT):raise ValueError('DECISION_MODULE_OUTSIDE_VERIFIED_CHECKOUT:'+str(p))
                rel=str(p.relative_to(ROOT))
                if name=='pp_planning._lidar_projection':
                    native='src/pp_planning/pp_planning/_lidar_projection.c'
                    if getattr(module,'SOURCE_SHA256',None)!=expected.get(native):raise ValueError('NATIVE_SOURCE_MISMATCH')
                    imported[name]=dict(path=rel,sha256=digest(p),compiled_source_sha256=module.SOURCE_SHA256)
                    continue
                if rel not in expected or digest(p)!=expected[rel]:raise ValueError('IMPORTED_DECISION_CODE_MISMATCH:'+rel)
                imported[name]=dict(path=rel,sha256=expected[rel])
        report.update(status='passed' if all(report['checks'].values()) else 'failed',bag=str(args.bag),mode=args.mode,
            decision_commit=DECISION if not args.working_tree else 'working_tree_source_sha256',
            requested_input_period_ms=getattr(args,'input_period_ms',0.),post_publish_drain_ms=getattr(args,'post_publish_drain_ms',25.),
            observed_input_period_ms=dict(minimum=min(input_intervals) if input_intervals else None,maximum=max(input_intervals) if input_intervals else None,mean=sum(input_intervals)/len(input_intervals) if input_intervals else None),
            decision_parent_commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
            artifact_commit_locator='git log -1 --format=%H -- results/zone_deadline_stopped_hold_20261111',
            decision_source_sha256=expected,imported_decision_modules=imported,
            source_files_sha256=source_hashes,recorded_topic_counts=counts,sent_topic_counts=dict(sent),
            own_static_TF_edges=sorted(static_edges),metadata_only_fusion=False,auxiliary_context_used=False,derived_clock=False,
            RGB_pixels_synthesized=False,recorded_decision_outputs_as_inputs=False,total_ego_ticks=len(rows),tick_range=[rows[0]['tick'],rows[-1]['tick']],
            school_zone_ticks=sum(r['school_zone'] for r in rows),school_zone_over_30_kmh_ticks=sum(r['over_30_kmh'] for r in rows),
            school_zone_max_kmh=max((abs(r['ego_speed'])*3.6 for r in rows if r['school_zone']),default=0.),
            first_input_failure=next((dict(tick=r['tick'],barrier_ready=r['input_barrier_ready'],missing=r['missing_frame_inputs']) for r in rows if not r['input_barrier_ready'] or r['missing_frame_inputs']),None),
            trial_options=dict(p0_trial=True,response_grace=True,integration_recovery=True,occluder_source='lidar' if args.mode=='lidar' else 'map'),
            extra_clock_without_ego_frame=len(extra_clocks),
            execution_scope='Individual source-verified ROS nodes; header-aligned input replay, not original DDS timing or counterfactual CARLA motion')
        for rel,h in expected.items():
            if digest(ROOT/rel)!=h:raise ValueError('DECISION_CODE_CHANGED_DURING_REPLAY:'+rel)
        for p,h in source_hashes.items():
            if digest(Path(p))!=h:raise ValueError('SOURCE_CHANGED_DURING_REPLAY:'+p)
        return report
    finally:
        replay.close();db.close()
        if not args.keep_index:(out/'input_index.sqlite3').unlink(missing_ok=True)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--bag',type=Path,required=True);p.add_argument('--mode',choices=['lidar','aeb'],required=True)
    p.add_argument('--output-root',type=Path,required=True);p.add_argument('--through-tick',type=int);p.add_argument('--keep-index',action='store_true')
    p.add_argument('--working-tree',action='store_true',help='Explicitly verify and record patched source hashes instead of requiring fe5 bytes')
    p.add_argument('--positive-clearance',action='store_true')
    p.add_argument('--post-publish-drain-ms',type=float,default=25.,help='Keep default for historical replay; 0 avoids an extra 25ms drain in a paced run')
    p.add_argument('--input-period-ms',type=float,default=0.,help='Optional minimum wall input period; 50ms models 20Hz arrivals, not original DDS delays')
    p.add_argument('--zone-deadline',action='store_true');p.add_argument('--stopped-hold-audit',action='store_true')
    a=p.parse_args();out=a.output_root.resolve();out.mkdir(parents=True,exist_ok=False)
    try:r=run(a,out)
    except Exception as e:r=dict(status='inconclusive',error=type(e).__name__+':'+str(e),decision_commit=DECISION)
    r.update(command=sys.argv,tool_sha256={str(f.relative_to(ROOT)):digest(f) for f in [Path(__file__),ROOT/'scripts/replay_recorded_recovery.py']})
    (out/'summary.json').write_text(json.dumps(r,ensure_ascii=False,indent=2)+'\n');print('FULL_SENSOR_RESULT',r['status'],out/'summary.json',flush=True)
    return 0 if r['status']=='passed' else 1 if r['status']=='failed' else 2
if __name__=='__main__':raise SystemExit(main())
