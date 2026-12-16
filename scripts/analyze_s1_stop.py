#!/usr/bin/env python3
"""Audit recorded S1 speed/stop evidence. Never infer obstacle truth or scenario PASS."""
import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path
from final_validation_core import sha


def number(value):
    if value in ('',None):return None
    result=float(value)
    if not math.isfinite(result):raise ValueError('NONFINITE_S1_SAMPLE')
    return result


def prepare(raw):
    rows=[]
    for item in raw:
        row=dict(item)
        for name in ('tick','stamp_ns'):
            row[name]=int(item[name])
        for name in ('route_s','speed','target_speed','zone_target_speed','zone_speed_limit'):
            row[name]=number(item.get(name))
        if row['route_s'] is None or row['speed'] is None or row['stamp_ns']<=0:
            raise ValueError('INVALID_S1_EGO')
        for name in ('target_count','zone_request_count','zone_info_count'):
            row[name]=int(item.get(name) or 0)
        # Withhold ambiguous outputs, without carrying the preceding request forward.
        row['zone_reason']=item.get('zone_reason') if row['zone_request_count']==1 else None
        row['candidates']=json.loads(item['zone_candidates_json']) if row['zone_info_count']==1 and item.get('zone_candidates_json') else None
        row['publication']=None
        values=json.loads(item.get('diagnostic_values_json') or '{}')
        published=[s['values'] for s in values.get('/planning/occluder_status',[])
                   if s.get('values',{}).get('event')=='ZONE_PUBLISHED']
        if len(published)==1:row['publication']=published[0]
        if rows and (row['tick']!=rows[-1]['tick']+1 or not 0<row['stamp_ns']-rows[-1]['stamp_ns']<=250_000_000):
            raise ValueError('S1_SEQUENCE_GAP_DUPLICATE_OR_REWIND')
        rows.append(row)
    if not rows:raise ValueError('NO_S1_SAMPLES')
    return rows


def context(row):
    publication=row['publication'] or {}
    return dict(tick=row['tick'],stamp_ns=row['stamp_ns'],route_s=row['route_s'],
        speed_mps=row['speed'],target_count=row['target_count'],target_speed_mps=row['target_speed'],
        target_source=row.get('source'),zone_request_count=row['zone_request_count'],
        zone_target_speed_mps=row['zone_target_speed'],zone_reason=row['zone_reason'],
        zone_info_count=row['zone_info_count'],candidates=row['candidates'],
        publication={name:publication.get(name) for name in (
            'zone_request_reason','zone_source','confirmed_source_tick','confirmed_age_ticks',
            'route_length_m','distance_to_route_end_m','calculation_error','unknown_stop')})


def intervals(rows,reason):
    groups=[]
    for row in rows:
        if row['zone_reason']!=reason:continue
        if not groups or row['tick']!=groups[-1][-1]['tick']+1:groups.append([])
        groups[-1].append(row)
    return [dict(first=context(g[0]),last=context(g[-1]),samples=len(g),
                 observed_span_s=(g[-1]['stamp_ns']-g[0]['stamp_ns'])/1e9) for g in groups]


def analyze(rows,events,scenario):
    if scenario.get('id')!='S1':raise ValueError('NOT_S1_SCENARIO')
    schools=[z for z in scenario.get('zones',[]) if z['type']=='SCHOOL_ZONE']
    if len(schools)!=1:raise ValueError('S1_REQUIRES_ONE_SCHOOL_ZONE')
    zone=schools[0]
    start,end,limit=(float(zone[k]) for k in ('s_start','s_end','speed_limit'))
    if not all(math.isfinite(v) for v in (start,end,limit)) or not start<end or limit<=0:
        raise ValueError('INVALID_S1_SCHOOL_ZONE')
    indexed={r['tick']:r for r in rows}
    for event in events:
        if event['tick'] not in indexed or event['stamp_ns']!=indexed[event['tick']]['stamp_ns']:
            raise ValueError('S1_EVENT_STAMP_MISMATCH')
    school=[r for r in rows if start<=r['route_s']<end]
    before=any(r['route_s']<start for r in rows)
    after=[r for r in rows if r['route_s']>=end]
    coverage=before and bool(school) and bool(after)
    first_block=next((i for i,r in enumerate(rows) if r['zone_reason']=='LIDAR_CORRIDOR_BLOCKED'),None)
    first_slow=next((r for r in rows[first_block:] if abs(r['speed'])<=.1),None) if first_block is not None else None
    missing=[r['tick'] for r in rows if r['zone_request_count']!=1 or r['zone_info_count']!=1 or r['publication'] is None]
    reasons=Counter(r['zone_reason'] or 'MISSING_OR_DUPLICATE_ZONE_REQUEST' for r in rows)
    candidates=[c for r in rows if r['candidates'] is not None for c in r['candidates']]
    return dict(schema='troy.s1.stop.v1',rows=len(rows),tick_range=[rows[0]['tick'],rows[-1]['tick']],
        school=dict(s_start=start,s_end=end,speed_limit_mps=limit,sampled_ticks=len(school),
            traversal_covered=coverage,
            max_sampled_speed_mps=max((abs(r['speed']) for r in school),default=None),
            sampled_speed_limit_respected=all(abs(r['speed'])<=limit+1e-6 for r in school) if coverage else None,
            over_limit_ticks=[r['tick'] for r in school if abs(r['speed'])>limit+1e-6]),
        after_school=dict(samples=len(after),max_sampled_speed_mps=max((r['speed'] for r in after),default=None),
            acceleration_above_school_limit_observed=any(r['speed']>limit+.1 for r in after) if after else None),
        zone_reasons=dict(reasons),corridor_blocked=intervals(rows,'LIDAR_CORRIDOR_BLOCKED'),
        unknown_stop=intervals(rows,'LIDAR_UNKNOWN_STOP'),
        first_block_context=[context(r) for r in rows[max(0,first_block-3):first_block+4]] if first_block is not None else [],
        first_low_speed_after_block=context(first_slow) if first_slow else None,
        missing_or_ambiguous_zone_evidence_ticks=missing,
        missing_or_duplicate_target_ticks=[r['tick'] for r in rows if r['target_count']!=1],
        candidate_ids=sorted({c['id'] for c in candidates}),
        route_finished_observed=any(e['event']=='route_finished' for e in events),
        collision_observed=any(e['event']=='collision' for e in events),
        physical_blockage_confirmed=None,projection_cause_confirmed=None,scenario_passed=None,
        qualification='Recorded samples only. A zero-gap candidate and route-end distance do not establish physical obstacle truth. Inspect same-run cloud/TF/route and video. Missing publications and requests are not filled; late COMPUTE_COMPLETED is not a second publication.')


def audit_capture(capture,evaluation):
    manifest=json.loads((capture/'capture.json').read_text())
    summary=json.loads((evaluation/'summary.json').read_text())
    if manifest['run_id']!=summary['run_id']:raise ValueError('RUN_ID_MISMATCH')
    for name in ('ticks.csv','events.json'):
        if summary.get('outputs_sha256',{}).get(name)!=sha(evaluation/name):
            raise ValueError('EVALUATION_HASH_MISMATCH:'+name)
    scenario_file=capture/'scenario.yaml'
    if sha(scenario_file)!=manifest['scenario_sha256']:raise ValueError('SCENARIO_HASH_MISMATCH')
    import yaml
    scenario=yaml.safe_load(scenario_file.read_text())
    with (evaluation/'ticks.csv').open() as stream:rows=prepare(list(csv.DictReader(stream)))
    result=analyze(rows,json.loads((evaluation/'events.json').read_text())['events'],scenario)
    result.update(run_id=manifest['run_id'],source_head=manifest['head'],
        parameters_verified=manifest.get('parameters_verified'),
        scenario_sha256=manifest['scenario_sha256'],
        inputs_sha256={name:sha(evaluation/name) for name in ('ticks.csv','events.json')},
        analyzer_sha256=sha(Path(__file__)))
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--capture',type=Path,required=True)
    p.add_argument('--evaluation',type=Path)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    try:
        if a.output.exists():raise ValueError('OUTPUT_EXISTS')
        result=audit_capture(a.capture,a.evaluation or a.capture/'evaluation')
        a.output.parent.mkdir(parents=True,exist_ok=True)
        a.output.write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
        print('S1_ANALYZED',result['rows'],result['zone_reasons'])
        return 0
    except Exception as error:
        print(type(error).__name__+': '+str(error))
        return 2


if __name__=='__main__':
    raise SystemExit(main())
