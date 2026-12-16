#!/usr/bin/env python3
"""Compact actual new-node receipts; no offline request is a CARLA pass."""
import argparse
from collections import Counter
import json
from pathlib import Path
from replay_recorded_recovery import digest
from run_uncertainty_originals import compact
from replay_uncertain_policy import write
ROOT=Path(__file__).resolve().parents[1]


def summarize(path):
    summary=json.loads((path/'summary.json').read_text());plan=json.loads((path/'input_plan.json').read_text())
    mismatch=[name for name,value in plan['source_sha256'].items() if digest(ROOT/name)!=value]
    if mismatch:raise ValueError('REPLAY_SOURCE_CHANGED:'+','.join(mismatch))
    rows=[json.loads(line) for line in (path/'ticks.jsonl').open()]
    continued=Counter();failed=Counter();unbound=Counter();release=Counter();held=Counter()
    first_support=None
    for row in rows:
        values=row.get('fusion',{}).get('values',{})
        continuation=json.loads(values.get('lidar_continuation','{}'))
        for item in continuation.get('tracks',[]):
            continued[item['track_id']]+=1
            if first_support is None:first_support=dict(tick=row['tick'],stamp_ns=row['stamp_ns'],track=item)
        if row['evaluation_selected']:
            for _,reason in json.loads(values.get('partial_issues','[]')):failed[reason]+=1
            evidence=json.loads(values.get('object_evidence_v1','{}'))
            for item in evidence.get('uncertain_objects',[]):
                if item.get('anchor') is None:unbound[item['reason']]+=1
            memory=row.get('pedestrian_memory',{})
            held.update(memory.get('held_ids',[]))
            for item in memory.get('release_evidence',{}).values():
                if item.get('released'):release[item.get('basis')]+=1
    first=summary.get('first_safe_move_request')
    first=({k:first.get(k) for k in ('tick','stamp_ns','ego_s','risk_speed','risk_emergency','target_speed','target_emergency','risk_reason')} if first else None)
    return dict(summary=compact(summary),safe_move_request_count=len(summary['safe_move_request_ticks']),
        first_move_request=first,first_continued_support=first_support,
        continuation_ticks_per_id=dict(continued),evaluation_unresolved_issues=dict(failed),
        evaluation_unbound_issues=dict(unbound),evaluation_held_ticks_per_id=dict(held),
        evaluation_release_bases=dict(release),replay_directory=str(path),
        original_bag_sha256=plan['bag_sha256'],capture_sha256=plan['capture_sha256'],
        original_capture_head=plan.get('capture_head'),recorded_model_sha256=plan.get('model_sha256'),
        original_runtime_verified=plan['original_runtime_verified'],
        explicit_assumptions=plan.get('runtime_profile',{}).get('explicit_assumptions',[]),
        source_head_at_run=plan['source_head'],verified_final_source_sha256=plan['source_sha256'],
        runtime_profile_sha256=plan['runtime_profile_sha256'],scope=plan.get('runtime_profile',{}).get('qualification'))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True)
    p.add_argument('--replay',action='append',required=True,help='NAME=completed replay directory')
    a=p.parse_args()
    if a.output.exists():raise ValueError('OUTPUT_EXISTS')
    result=dict(schema='troy.continuation-receipts.v1',cases={},scenario_passed=None,new_CARLA_runs=0)
    for arg in a.replay:
        name,path=arg.split('=',1);result['cases'][name]=summarize(Path(path))
    a.output.parent.mkdir(parents=True,exist_ok=True);write(a.output,result)
