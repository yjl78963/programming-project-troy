#!/usr/bin/env python3
"""Check observed S2/S7 stop-release-restart phases; no control or GT input."""
import argparse
import csv
import json
import math
from pathlib import Path
from final_validation_core import sha


def prepare(raw):
    rows=[]
    for item in raw:
        row=dict(item)
        row.update(tick=int(item['tick']),stamp_ns=int(item['stamp_ns']),speed=float(item['speed']))
        for key in ('target_speed','risk_target_speed'):
            row[key]=float(item[key]) if item.get(key) not in ('',None) else None
        row['target_count']=int(item.get('target_count') or 0)
        row['mode']=int(item['mode']) if item.get('mode') not in ('',None) else None
        if (not math.isfinite(row['speed']) or row['stamp_ns']<=0
            or any(row[k] is not None and not math.isfinite(row[k]) for k in ('target_speed','risk_target_speed'))):
            raise ValueError('INVALID_SEQUENCE_SAMPLE')
        if rows and (row['tick']!=rows[-1]['tick']+1 or not 0<row['stamp_ns']-rows[-1]['stamp_ns']<=250_000_000):
            raise ValueError('SEQUENCE_GAP_DUPLICATE_OR_REWIND')
        values=json.loads(item.get('diagnostic_values_json') or '{}')
        releases=[];evidence={}
        for diagnostic in values.get('/planning/risk_status',[]):
            data=diagnostic.get('values',{})
            releases.extend(int(v) for v in data.get('released_track_ids','').split(',') if v)
            evidence.update(json.loads(data.get('release_evidence') or '{}'))
        row['released_track_ids']=releases
        row['release_evidence']=evidence
        rows.append(row)
    if not rows:raise ValueError('NO_SEQUENCE_SAMPLES')
    return rows


def sequence(rows,events,*,expected=2,restart_speed=.2):
    if expected not in (1,2) or not math.isfinite(restart_speed) or restart_speed<=.1:
        raise ValueError('INVALID_SEQUENCE_POLICY')
    indexed={r['tick']:r for r in rows}
    for event in events:
        if event['tick'] not in indexed or indexed[event['tick']]['stamp_ns']!=event['stamp_ns']:
            raise ValueError('SEQUENCE_EVENT_STAMP_MISMATCH')
    triggers=sorted([e for e in events if e['event']=='pedestrian_trigger'],key=lambda e:e['tick'])
    groups=[];group=[]
    for row in rows+[None]:
        if row is not None and abs(row['speed'])<=.1:
            group.append(row)
        else:
            if group:groups.append(group)
            group=[]
    phases=[]
    for index,trigger in enumerate(triggers[:expected]):
        limit=triggers[index+1]['tick'] if index+1<len(triggers) else rows[-1]['tick']
        stop=None
        for group in groups:
            clipped=[r for r in group if trigger['tick']<=r['tick']<limit]
            if len(clipped)>1 and clipped[-1]['stamp_ns']-clipped[0]['stamp_ns']>=500_000_000:
                stop=clipped;break
        release=next((r for r in rows if stop and stop[0]['tick']<=r['tick']<limit
                      and r['released_track_ids']),None)
        confirmation=None
        if release:
            evidence=[release['release_evidence'].get(str(identifier)) for identifier in release['released_track_ids']]
            if all(e is not None for e in evidence):
                confirmation=all(e.get('released') is True and e.get('basis') in (
                    'OBSERVED_OPPOSITE_SIDE','OBSERVED_BEHIND_EGO')
                    and type(e.get('elapsed_ns')) is int and e['elapsed_ns']>=10**9 for e in evidence)
        restarted=next((r for r in rows if release and release['tick']<r['tick']<=limit
                        and r['speed']>=restart_speed),None)
        pedestrian_stop=bool(stop and any(r.get('risk_decision')=='PEDESTRIAN_YIELD'
            and r['risk_target_speed']==0. and r['target_speed']==0. and r['target_count']==1 for r in stop))
        phases.append(dict(actor_id=trigger['actor_id'],trigger_tick=trigger['tick'],
            stop_start_tick=stop[0]['tick'] if stop else None,
            stop_end_tick=stop[-1]['tick'] if stop else None,
            pedestrian_stop_request_observed=pedestrian_stop,
            release_tick=release['tick'] if release else None,
            released_tracking_ids=release['released_track_ids'] if release else [],
            positive_clearance_confirmed=confirmation,restart_tick=restarted['tick'] if restarted else None,
            restart_speed_mps=restarted['speed'] if restarted else None))
    checks=dict(expected_trigger_count=len(triggers)==expected,
        distinct_trigger_actor_ids=len(triggers)==expected and len({e['actor_id'] for e in triggers})==expected,
        no_MRM_MRC_in_sequence=(all(r['mode'] not in (2,3) for r in rows)
                               if all(r['mode'] is not None for r in rows) else None),
        route_finished=any(e['event']=='route_finished' for e in events))
    for i in range(expected):
        phase=phases[i] if i<len(phases) else None
        for name,value in (
            ('stop_observed',bool(phase and phase['stop_start_tick'] is not None)),
            ('pedestrian_stop_request',bool(phase and phase['pedestrian_stop_request_observed'])),
            ('release_logged',bool(phase and phase['release_tick'] is not None)),
            ('positive_clearance',phase['positive_clearance_confirmed'] if phase else None),
            ('actual_restart',bool(phase and phase['restart_tick'] is not None))):
            checks[f'pedestrian_{i+1}_{name}']=value
    if expected==2:
        checks['second_trigger_after_first_restart']=bool(len(phases)==2 and
            phases[0]['restart_tick'] is not None and phases[0]['restart_tick']<=phases[1]['trigger_tick'])
    return dict(schema='troy.yield.sequence.v1',expected_pedestrians=expected,
        actual_restart_threshold_mps=restart_speed,phases=phases,checks=checks,
        sequence_observed=all(v is True for v in checks.values()),
        collision_observed=any(e['event']=='collision' for e in events),
        collision_log_complete=None,scenario_passed=None,
        qualification='Observed phase checks only. CARLA actor IDs and perception tracking IDs are separate; no identity mapping is inferred. Collision completeness/clearance require separate review.')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--capture',type=Path,required=True)
    p.add_argument('--evaluation',type=Path)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    try:
        if a.output.exists():raise ValueError('OUTPUT_EXISTS')
        evaluation=a.evaluation or a.capture/'evaluation'
        manifest=json.loads((a.capture/'capture.json').read_text())
        summary=json.loads((evaluation/'summary.json').read_text())
        if manifest['run_id']!=summary['run_id']:raise ValueError('RUN_ID_MISMATCH')
        for name in ('ticks.csv','events.json'):
            if summary.get('outputs_sha256',{}).get(name)!=sha(evaluation/name):
                raise ValueError('EVALUATION_HASH_MISMATCH:'+name)
        import yaml
        scenario_file=a.capture/'scenario.yaml'
        if sha(scenario_file)!=manifest['scenario_sha256']:raise ValueError('SCENARIO_HASH_MISMATCH')
        scenario=yaml.safe_load(scenario_file.read_text())
        if scenario['id'] not in ('S2','S7'):raise ValueError('NOT_S2_OR_S7')
        expected=2 if scenario['id']=='S7' else 1
        threshold=float(scenario['pedestrians'][1]['min_ego_speed']) if expected==2 else .2
        with (evaluation/'ticks.csv').open() as stream:rows=prepare(list(csv.DictReader(stream)))
        events=json.loads((evaluation/'events.json').read_text())['events']
        result=sequence(rows,events,expected=expected,restart_speed=threshold)
        result.update(run_id=manifest['run_id'],source_head=manifest['head'],
            scenario_sha256=manifest['scenario_sha256'],parameters_verified=manifest['parameters_verified'],
            source_csv_sha256=sha(evaluation/'ticks.csv'),analyzer_sha256=sha(Path(__file__)))
        a.output.parent.mkdir(parents=True,exist_ok=True)
        a.output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
        print(json.dumps(dict(sequence_observed=result['sequence_observed'],checks=result['checks'])))
        return 0
    except Exception as error:
        print(type(error).__name__+': '+str(error))
        return 2


if __name__=='__main__':
    raise SystemExit(main())
