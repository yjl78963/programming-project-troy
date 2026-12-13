"""Recorded scenario evidence shared by batch review; never controls the vehicle."""
import csv
import json
import math
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/pp_eval'))
from final_validation_core import sha
from analyze_s3_motion import boolean, crossing
from final_experiment_policy import entry_check,stopping_screen
from final_candidate_geometry import compare_geometry


def optional_number(value):
    if value in (None,''):return None
    number=float(value)
    if not math.isfinite(number):raise ValueError('NONFINITE_REVIEW_SAMPLE')
    return number


def samples(raw):
    rows=[]
    for item in raw:
        row=dict(item,tick=int(item['tick']),stamp_ns=int(item['stamp_ns']))
        for key in ('route_s','ego_front_route_s','speed','accel','target_speed','brake','throttle','zone_target_speed'):
            row[key]=optional_number(item.get(key))
        if row['speed'] is None or row['route_s'] is None or row['stamp_ns']<=0:
            raise ValueError('INVALID_REVIEW_EGO')
        for key in ('target_count','mode_count','cmd_count','health_count'):
            row[key]=int(item.get(key) or 0)
        row['mode']=int(item['mode']) if item.get('mode') not in (None,'') else None
        row['camera_ok']=boolean(item.get('camera_ok'))
        row['emergency']=boolean(item.get('emergency'))
        row['gt_visibility_frame_available']=boolean(item.get('gt_visibility_frame_available'))
        for key in ('ground_truth_json','predictions_json'):
            row[key]=json.loads(item[key]) if item.get(key) not in (None,'') else None
        row['object_track_ids']=json.loads(item['object_track_ids']) if item.get('object_track_ids') not in (None,'') else None
        row['critical_track_id']=int(item['critical_track_id']) if item.get('critical_track_id') not in (None,'') else None
        if rows and (row['tick']!=rows[-1]['tick']+1 or not 0<row['stamp_ns']-rows[-1]['stamp_ns']<=250_000_000):
            raise ValueError('REVIEW_SEQUENCE_GAP_DUPLICATE_OR_REWIND')
        rows.append(row)
    if not rows:raise ValueError('NO_REVIEW_SAMPLES')
    return rows


def validate_events(rows,events):
    indexed={r['tick']:r for r in rows}
    for event in events:
        if event['tick'] not in indexed or indexed[event['tick']]['stamp_ns']!=event['stamp_ns']:
            raise ValueError('REVIEW_EVENT_STAMP_MISMATCH')


def fault_timeline(rows,faults):
    validate_events(rows,faults)
    starts=[f for f in faults if f.get('fault_id')=='F1' and f.get('target')=='camera_front' and f.get('active') is True]
    phases=[]
    for start in starts:
        end=next((f for f in faults if f['tick']>start['tick'] and f.get('fault_id')=='F1'
                  and f.get('target')=='camera_front' and f.get('active') is False),None)
        window=[r for r in rows if start['tick']<=r['tick'] and (end is None or r['tick']<=end['tick'])]
        first=lambda predicate:next((r for r in window if predicate(r)),None)
        at=window[0]
        moving=abs(at['speed'])>.1
        previous=next((r for r in reversed(rows) if r['tick']<start['tick']),None)
        decelerating_before=(previous['accel']<-.1) if previous is not None and previous['accel'] is not None else None
        onset_identifiable=decelerating_before is False
        health=first(lambda r:r['health_count']==1 and r['camera_ok'] is False)
        mode=first(lambda r:r['mode_count']==1 and r['mode']==2)
        command=first(lambda r:r['cmd_count']==1 and r['brake'] is not None and r['brake']>0)
        # Measured acceleration and actual speed reduction are separate evidence.
        decel=first(lambda r:moving and r['accel'] is not None and r['accel']<-.1 and abs(r['speed'])<abs(at['speed'])-.01)
        stopped=None;group=[]
        for r in window:
            group=group+[r] if abs(r['speed'])<=.1 else []
            if group and r['stamp_ns']-group[0]['stamp_ns']>=500_000_000:
                stopped=group[0];break
        def evidence(row):
            return dict(tick=row['tick'],stamp_ns=row['stamp_ns'],delay_s=(row['stamp_ns']-start['stamp_ns'])/1e9) if row else None
        coverage=dict(health=all(r['health_count']==1 and r['camera_ok'] is not None for r in window),
                      mode=all(r['mode_count']==1 for r in window),
                      command=all(r['cmd_count']==1 for r in window),
                      acceleration=all(r['accel'] is not None for r in window))
        phases.append(dict(injection=start,injection_end=end,moving_at_injection=moving,decelerating_before_injection=decelerating_before,
            first_camera_fault=evidence(health),first_MRM=evidence(mode),first_brake_command=evidence(command),
            first_measured_deceleration=evidence(decel),sustained_stop=evidence(stopped),coverage=coverage,
            deceleration_within_0p5s=(decel['stamp_ns']-start['stamp_ns']<=500_000_000) if moving and onset_identifiable and decel and coverage['acceleration'] else (False if moving and onset_identifiable and coverage['acceleration'] and window[-1]['stamp_ns']-start['stamp_ns']>=500_000_000 else None),
            MRM_observed=mode is not None if coverage['mode'] else None,
            stop_completed=stopped is not None if moving else None))
    return dict(injection_count=len(starts),phases=phases,scenario_passed=None,
        qualification='Simulation header times. Braking command, measured deceleration and sustained physical stop are distinct. A stationary injection does not establish stopping performance. Missing/duplicate telemetry stays unknown.')


def detection_metrics(rows):
    from pp_eval.detection_metrics_core import Frame,Truth,Prediction,Policy,evaluate
    frames=[]
    for row in rows:
        truth=row['ground_truth_json'];predicted=row['predictions_json']
        frames.append(Frame(row['tick'],row['stamp_ns'],
            tuple(Truth(**t) for t in truth) if truth is not None else None,
            tuple(Prediction(**p) for p in predicted) if predicted is not None else None))
    result=evaluate(frames,Policy(confidence_threshold=.7))
    visibility=all(r['gt_visibility_frame_available'] is True for r in rows)
    if not visibility:result.update(status='incomplete',metrics=None,per_object=None)
    return dict(status=result['status'],policy=result['policy'],coverage=result['coverage'],
        counts=result['counts_on_complete_frames'],metrics=result['metrics'],
        gt_exclusions=result['gt_exclusions'],gt_excluded_count=result['gt_excluded_count'],
        visibility_receipts_complete=visibility,scope='Maximum-cardinality IoU>=0.5 person matches, confidence>=0.7, visible_pixels>=40, range<=30m. Missing GT/detections/visibility receipts withhold aggregate metrics.')


def observation_to_brake(rows):
    phases=[]
    seen=set()
    for current in rows:
        identity=current.get('critical_track_id')
        if current.get('risk_decision')!='PEDESTRIAN_YIELD' or identity in (None,0) or identity in seen:continue
        seen.add(identity)
        first=next((r for r in rows if r['tick']<=current['tick'] and r['object_track_ids'] is not None and identity in r['object_track_ids']),None)
        previous=next((r for r in reversed(rows) if first and r['tick']<first['tick']),None)
        onset=bool(previous and previous['cmd_count']==1 and previous['brake']==0.)
        brake=next((r for r in rows if first and r['tick']>=first['tick'] and r['cmd_count']==1 and r['brake'] is not None and r['brake']>0.),None)
        complete=bool(first and brake and all(r['cmd_count']==1 for r in rows if first['tick']<=r['tick']<=brake['tick']))
        delay=(brake['stamp_ns']-first['stamp_ns'])/1e9 if complete and onset else None
        phases.append(dict(critical_tracking_id=identity,first_valid_object_tick=first['tick'] if first else None,
            first_positive_brake_tick=brake['tick'] if brake else None,delay_s=delay,
            at_most_two_ticks=(brake['tick']-first['tick']<=2) if delay is not None else None))
    return dict(phases=phases,scope='First recorded valid perception object for each subsequently critical pedestrian tracking ID to first positive ControlCmd.brake. Existing braking, missing object/command evidence or no critical-ID link leaves latency unknown. CARLA actor IDs are not perception tracking IDs.')


def review(rows,events,faults,scenario,summary):
    validate_events(rows,events)
    schools=[]
    for z in scenario.get('zones',[]):
        if z['type']!='SCHOOL_ZONE':continue
        selected=[r for r in rows if z['s_start']<=r['route_s']<z['s_end']]
        motion=[dict(r,time_ns=r['stamp_ns']) for r in rows]
        enter=crossing(motion,float(z['s_start']));leave=crossing(motion,float(z['s_end']))
        complete=enter is not None and leave is not None
        # Use both samples bracketing entry; never claim an exact measured boundary speed.
        bracket=[r for r in rows if enter and r['tick'] in (enter['before_tick'],enter['after_tick'])]
        schools.append(dict(start_m=z['s_start'],end_m=z['s_end'],limit_mps=z['speed_limit'],
            front_geometry_complete=all(r['ego_front_route_s'] is not None for r in rows),
            front_inside_over_30_ticks=[r['tick'] for r in rows if r['ego_front_route_s'] is not None
                and z['s_start']<=r['ego_front_route_s']<z['s_end'] and abs(r['speed'])*3.6>30.],
            front_speed_criterion_passed=(all(abs(r['speed'])*3.6<=30. for r in rows
                if z['s_start']<=r['ego_front_route_s']<z['s_end'])
                if all(r['ego_front_route_s'] is not None for r in rows)
                and any(r['ego_front_route_s']<z['s_start'] for r in rows)
                and any(r['ego_front_route_s']>=z['s_end'] for r in rows) else None),
            coverage=complete,interpolated_duration_s=(leave['time_ns']-enter['time_ns'])/1e9 if complete else None,
            sampled_over_30_ticks=[r['tick'] for r in selected if abs(r['speed'])*3.6>30.+1e-6],
            entry_bracketing_max_speed_mps=max((abs(r['speed']) for r in bracket),default=None),
            entry_both_samples_at_most_30=all(abs(r['speed'])*3.6<=30.+1e-6 for r in bracket) if bracket else None))
    planning=[r for r in rows if r.get('source')=='zone' and r.get('zone_reason')=='lidar:APPROACH_LOWER_LIMIT'
              and r['target_count']==1 and r['emergency'] is False]
    planned_complete=bool(planning) and all(r['accel'] is not None for r in planning)
    detection=detection_metrics(rows);reaction=observation_to_brake(rows)
    start=next((e for e in events if e['event']=='scenario_start'),None)
    initial=next((r['speed'] for r in rows if start and r['tick']==start['tick']),None)
    entry=entry_check(scenario.get('initial_ego_speed_mps'),initial) if initial is not None else dict(required=scenario.get('initial_ego_speed_mps') is not None,within_band=None)
    geometry=[]
    for row in rows:
        reference=json.loads(row['map_candidate_reference_json']) if row.get('map_candidate_reference_json') else None
        observed=json.loads(row['zone_candidates_json']) if row.get('zone_candidates_json') else None
        if reference is not None and observed is not None:
            geometry.append(dict(tick=row['tick'],comparisons=compare_geometry(observed,reference)))
    return dict(schema='troy.final.scenario.review.v1',scenario_id=scenario['id'],variant=scenario.get('variant'),
        road_env=scenario.get('road_env'),schools=schools,initial_entry_speed=entry,candidate_geometry=geometry,
        planned_zone_deceleration_max_mps2=max(max(0.,-r['accel']) for r in planning) if planned_complete else None,
        planned_zone_deceleration_ticks=[r['tick'] for r in planning],
        pedestrian_triggers=[dict(e,actual_ego_speed_mps=next(r['speed'] for r in rows if r['tick']==e['tick']),stopping_model=stopping_screen(abs(next(r['speed'] for r in rows if r['tick']==e['tick'])),max(0.,e.get('value',0.)))) for e in events if e['event']=='pedestrian_trigger'],
        fault=fault_timeline(rows,faults) if scenario.get('faults') else None,
        route_finished=summary.get('route_finished'),collision_observed=summary.get('collision_observed'),
        minimum_stop_front_clearance_m=summary.get('minimum_stop_front_clearance_m'),
        bridge_cycle_p95_ms=summary.get('bridge_cycle_p95_ms'),
        perception_judgment_50ms_confirmed=(summary['perception_judgment_max_ms']<=50.) if summary.get('perception_judgment_all_frames_covered') is True else None,
        perception_judgment_p95_ms=summary.get('perception_judgment_p95_ms'),observation_to_brake=reaction,
        visible_pedestrian_detection=detection,scenario_passed=None,
        qualification='Evidence review, not automatic scenario acceptance. Bridge sensor wait/control elapsed time is not pure perception+judgment compute. Observation latency and visibility recall require matched sensor/GT review. Planned deceleration covers identified Zone approach samples only.')


def load_capture(capture,evaluation=None):
    capture=Path(capture);evaluation=Path(evaluation or capture/'evaluation')
    manifest=json.loads((capture/'capture.json').read_text())
    summary=json.loads((evaluation/'summary.json').read_text())
    if summary['run_id']!=manifest['run_id']:raise ValueError('RUN_ID_MISMATCH')
    if summary.get('source_head')!=manifest['head']:raise ValueError('SOURCE_HEAD_MISMATCH')
    for name in ('ticks.csv','events.json'):
        if sha(evaluation/name)!=summary.get('outputs_sha256',{}).get(name):
            raise ValueError('EVALUATION_HASH_MISMATCH:'+name)
    if sha(capture/'scenario.yaml')!=manifest['scenario_sha256']:raise ValueError('SCENARIO_HASH_MISMATCH')
    import yaml
    scenario=yaml.safe_load((capture/'scenario.yaml').read_text())
    with (evaluation/'ticks.csv').open() as stream:rows=samples(list(csv.DictReader(stream)))
    events=json.loads((evaluation/'events.json').read_text())
    return manifest,summary,scenario,rows,events


def review_capture(capture,evaluation=None):
    manifest,summary,scenario,rows,events=load_capture(capture,evaluation)
    result=review(rows,events['events'],events['faults'],scenario,summary)
    if scenario['id']=='S1':
        from analyze_s1_stop import analyze,prepare
        result['s1_stop_analysis']=analyze(prepare(rows),events['events'],scenario)
    if scenario['id']=='S3':
        from analyze_s3_motion import normalize,audit
        motion,clock=normalize(rows)
        result['s3_motion']=audit(motion,clock)
    if scenario['id'] in ('S2','S5','S6','S7') and not scenario.get('faults'):
        from analyze_yield_sequence import prepare,sequence
        expected=2 if scenario['id']=='S7' else 1
        threshold=float(scenario['pedestrians'][1]['min_ego_speed']) if expected==2 else .2
        result['yield_sequence']=sequence(prepare(rows),events['events'],expected=expected,restart_speed=threshold)
    result.update(run_id=manifest['run_id'],parameters_verified=manifest.get('parameters_verified'),
                  source_head=manifest['head'],scenario_sha256=manifest['scenario_sha256'])
    return result
