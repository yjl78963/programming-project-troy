#!/usr/bin/env python3
"""Compare methods only after matching recorded condition/source/physics evidence."""
import argparse
import json
from pathlib import Path
from final_scenario_review import load_capture, review
from final_validation_core import sha


def comparison_key(manifest,summary):
    geometry=summary.get('geometry_metadata') or {}
    needed=('map','server_version','weather','physics','fixed_delta_seconds','ego_type_id')
    missing=[name for name in needed if geometry.get(name) is None]
    key=dict(scenario_sha256=manifest['scenario_sha256'],model_sha256=manifest.get('model_sha256'),
        source_sha256=manifest.get('source_sha256'),capture_settings=manifest.get('capture_settings'),
        live_condition_parameters=manifest.get('live_condition_parameters'),geometry={name:geometry.get(name) for name in needed})
    if manifest.get('origin')!='carla':missing.append('CARLA_capture_origin')
    if not key['model_sha256']:missing.append('model_sha256')
    if not key['source_sha256']:missing.append('source_sha256')
    for name in ('capture_settings','live_condition_parameters'):
        if not key[name]:missing.append(name)
    if manifest.get('parameters_verified') is not True:missing.append('verified_live_parameters')
    if manifest.get('status')!='captured_requires_scenario_review':missing.append('complete_capture')
    return key,missing


def compare_data(proposed,baseline,fixed=None):
    runs=[proposed,baseline]+([fixed] if fixed else [])
    methods=[r[0].get('method') for r in runs]
    if methods[:2]!=['proposed','aeb'] or fixed and methods[-1]!='fixed_slow':
        raise ValueError('COMPARISON_METHOD_MISMATCH')
    keys=[comparison_key(m,s) for m,s,_,_,_ in runs]
    missing={methods[i]:v[1] for i,v in enumerate(keys) if v[1]}
    identical=all(value[0]==keys[0][0] for value in keys[1:])
    comparable=not missing and identical
    details=[]
    for manifest,summary,scenario,rows,events in runs:
        report=review(rows,events['events'],events['faults'],scenario,summary)
        details.append(dict(method=manifest['method'],run_id=manifest['run_id'],
            route_finished=report['route_finished'],collision_observed=report['collision_observed'],
            school_duration_s=report['schools'][0]['interpolated_duration_s'] if len(report['schools'])==1 else None,
            minimum_stop_front_clearance_m=report['minimum_stop_front_clearance_m'],entry_speed=report['initial_entry_speed']))
    entry_ok=all(not r['entry_speed']['required'] or r['entry_speed']['within_band'] is True for r in details)
    comparable=comparable and entry_ok
    duration=[r['school_duration_s'] for r in details[:2]]
    ratio=(duration[0]/duration[1]-1) if comparable and proposed[2]['id']=='S3' and all(v is not None and v>0 for v in duration) and all(r['route_finished'] is True for r in details[:2]) else None
    return dict(schema='troy.final.comparison.v1',conditions_comparable=comparable,
        recorded_conditions_identical=identical,missing_condition_evidence=missing,
        runs=details,school_time_increase_vs_AEB=ratio,S3_at_most_20percent=ratio<=.2 if ratio is not None else None,
        scenario_passed=None,
        qualification='Equal scenario includes seed, route, weather request, occluder, triggers and requested speed caps. Actual physics/weather/server, model, complete capture and source hashes must also match. Grid entry must satisfy the declared measured-speed band. Stopping-distance screening is uncalibrated and no collision is excluded as unavoidable. Bridge timing is not pure CPU cost.')


def compare_captures(proposed,baseline,fixed=None):
    return compare_data(load_capture(proposed),load_capture(baseline),load_capture(fixed) if fixed else None)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--proposed',type=Path,required=True)
    p.add_argument('--aeb',type=Path,required=True);p.add_argument('--fixed-slow',type=Path)
    p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():raise ValueError('OUTPUT_EXISTS')
    result=compare_captures(a.proposed,a.aeb,a.fixed_slow)
    a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print('COMPARISON',result['conditions_comparable'],result['S3_at_most_20percent'])
    return 0

if __name__=='__main__':raise SystemExit(main())
