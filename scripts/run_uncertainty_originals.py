#!/usr/bin/env python3
"""Run full-prefix original CDR diagnostics and paired source comparisons.

The absent recorded rule detector is an explicit scope limit. This runner never
substitutes old decisions or labels a base-Risk diagnostic as a full-rule pass.
"""
import argparse
from collections import Counter
import csv
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import subprocess
import sys

from replay_recorded_recovery import digest
from replay_uncertain_policy import INPUTS, write

ROOT=Path(__file__).resolve().parents[1]
CASES=('s2_norule','s2_rule','lap290_a','lap290_b','s6_rule','lap_kids','lap_props')


def evaluation_boundary(case):
    with (case/'evaluation/ticks.csv').open() as stream:rows=list(csv.DictReader(stream))
    index=len(rows)-1
    while index>0 and abs(float(rows[index-1]['speed']))<=.1:index-=1
    return int(rows[index]['tick'])


def compact(summary):
    return {key:value for key,value in summary.items() if key not in ('safe_move_request_ticks','first_safe_move_request')}


def compare(left,right):
    def load(path):
        with (path/'ticks.jsonl').open() as stream:
            return {int(r['tick']):r for r in map(json.loads,stream)}
    a,b=load(left),load(right);common=sorted(a.keys()&b.keys())
    differences=Counter();examples={}
    for tick in common:
        x,y=a[tick],b[tick]
        if x['stamp_ns']!=y['stamp_ns']:raise ValueError('COMPARISON_STAMP_MISMATCH')
        tests=dict(fusion_reason=x['fusion'].get('reason')!=y['fusion'].get('reason'),
            risk_speed=x['risk_speed']!=y['risk_speed'],risk_emergency=x['risk_emergency']!=y['risk_emergency'],
            target_speed=x['target_speed']!=y['target_speed'],mode=x['mode']!=y['mode'])
        for field,different in tests.items():
            if different:
                differences[field]+=1
                examples.setdefault(field,dict(tick=tick,left=x,right=y))
    p=json.loads((left/'input_plan.json').read_text());q=json.loads((right/'input_plan.json').read_text())
    if p['bag_sha256']!=q['bag_sha256'] or p['runtime_profile_sha256']!=q['runtime_profile_sha256']:
        raise ValueError('COMPARISON_INPUT_OR_PROFILE_MISMATCH')
    return dict(scope='same aligned CDR input and declared profile; base Risk where rule detections absent',
        left_source=p['source_head'],right_source=q['source_head'],ticks=len(common),
        left_ticks=len(a),right_ticks=len(b),same_input_sha256=p['bag_sha256'],
        differences=dict(differences),first_examples=examples,
        new_CARLA_runs=0,full_rule_regression_determined=False)


def run(args):
    if args.output.exists():raise ValueError('OUTPUT_EXISTS')
    if args.output.resolve().is_relative_to(args.archive.resolve()):raise ValueError('OUTPUT_INSIDE_ORIGINALS')
    args.output.mkdir(parents=True)
    result=dict(started_utc=datetime.now(timezone.utc).isoformat(),archive=str(args.archive.resolve()),
        source=str(ROOT),cases={},offline_delivery_gate=False,new_CARLA_runs=0,
        evaluation_boundary='final recorded stationary suffix (abs(speed)<=0.1), not GT crossing completion',
        rule_scope='recorded /perception/rule_detections absent: explicit base-Risk diagnostics only')
    for name in args.only:
        case=args.archive/name;out=args.output/name;out.mkdir()
        profile=out/'runtime.json'
        prepare=[sys.executable,'-B',str(ROOT/'scripts/prepare_uncertainty_replay.py'),
            '--capture-dir',str(case),'--ground-z','0','--output',str(profile)]
        subprocess.run(prepare,check=True,stdout=subprocess.PIPE,text=True)
        capture=json.loads((case/'capture.json').read_text())
        rules='rule_stops:=true' in capture['launch_command']
        boundary=evaluation_boundary(case)
        common=[sys.executable,'-B',str(ROOT/'scripts/replay_uncertain_policy.py'),
            '--bag',str(case/'bag'),'--capture',str(case/'capture.json'),'--runtime',str(profile),
            '--allow-declared-profile','--evaluation-start-tick',str(boundary)]
        if rules:common+=['--base-risk-only']
        def invoke(label,source,index=None):
            target=out/label
            cmd=common+['--source-root',str(source),'--output',str(target),'--keep-index']
            if index:cmd+=['--input-index',str(index)]
            with (out/(label+'.log')).open('w') as log:
                proc=subprocess.run(cmd,stdout=log,stderr=subprocess.STDOUT)
            summary=json.loads((target/'summary.json').read_text())
            print(name,label,summary['status'],'exit',proc.returncode,flush=True)
            return dict(command=cmd,exit_code=proc.returncode,summary=compact(summary))
        entry=dict(evaluation_start_tick=boundary,full_rules_blocked=rules,
            full_rule_block_reason='ORIGINAL_INPUT_TOPICS_MISSING:/perception/rule_detections' if rules else None)
        entry['modified']=invoke('modified',ROOT)
        result['cases'][name]=entry;write(args.output/'batch.json',result)
        index=out/'modified/input_index.sqlite'
        if index.exists() and (out/'modified/input_index.manifest.json').exists():
            if args.baseline_source:
                entry['pr6']=invoke('pr6',args.baseline_source,index)
                if (out/'pr6/ticks.jsonl').exists():entry['modified_vs_pr6']=compare(out/'modified',out/'pr6')
            if name=='s6_rule' and args.pr5_source:
                entry['pr5']=invoke('pr5',args.pr5_source,index)
                if (out/'pr6/ticks.jsonl').exists() and (out/'pr5/ticks.jsonl').exists():
                    entry['pr5_vs_pr6']=compare(out/'pr5',out/'pr6')
            # Only the task-owned derivative is deleted; source bags stay read-only.
            if not args.keep_indexes:index.unlink()
        write(args.output/'batch.json',result)
    result['finished_utc']=datetime.now(timezone.utc).isoformat();write(args.output/'batch.json',result)
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--archive',type=Path,required=True);parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--only',nargs='+',choices=CASES,default=list(CASES))
    parser.add_argument('--baseline-source',type=Path);parser.add_argument('--pr5-source',type=Path)
    parser.add_argument('--keep-indexes',action='store_true')
    run(parser.parse_args())
