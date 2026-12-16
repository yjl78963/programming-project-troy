#!/usr/bin/env python3
"""Prepare a declared replay profile from the real run's dumps; never invent missing dumps."""
import argparse
import json
import math
import os
from pathlib import Path
import sys

import yaml
from replay_recorded_recovery import digest

ROOT=Path(__file__).resolve().parents[1]


def prepare(capture_dir,output,ground_z):
    if output.exists():raise ValueError('OUTPUT_EXISTS')
    if output.resolve().is_relative_to(capture_dir.resolve()):raise ValueError('OUTPUT_MUST_BE_SEPARATE_FROM_CAPTURE')
    if not math.isfinite(ground_z):raise ValueError('FINITE_GROUND_ASSUMPTION_REQUIRED')
    capture_path=capture_dir/'capture.json';capture=json.loads(capture_path.read_text());witnesses=[]
    def node_file(name):
        path=capture_dir/(name+'.yaml')
        data=yaml.safe_load(path.read_text());node=data.get('/'+name,data.get(name))
        witnesses.append(dict(path=os.path.relpath(path.resolve(),output.parent.resolve()),
                              sha256=digest(path),description='received same-run ROS parameter dump: '+name))
        return node['ros__parameters']
    nodes={n:node_file(n) for n in ('risk_evaluator','zone_manager','supervisor')}
    missing=[]
    for name in ('fusion_tracker','health_monitor'):
        path=capture_dir/(name+'.yaml')
        if path.exists():nodes[name]=node_file(name)
        else:
            missing.append(name+' same-run parameter dump')
            nodes[name]=(yaml.safe_load((ROOT/'src/pp_bringup/config/fusion_tracker.yaml').read_text())[name]['ros__parameters']
                         if name=='fusion_tracker' else dict(use_sim_time=True))
    nodes['risk_evaluator']['uncertainty_bounds_contract']=''
    nodes['fusion_tracker']['uncertainty_bounds_contract']=''
    witnesses.append(dict(path=os.path.relpath(capture_path.resolve(),output.parent.resolve()),
                          sha256=digest(capture_path),description='original capture/launch/source/model/bag manifest'))
    result=dict(schema='troy.policy-replay-profile.v1',
        qualification='declared_profile_not_original_condition_verified',
        run_id=capture['run_id'],capture_sha256=digest(capture_path),
        bound_bag_sha256=list(capture.get('bag_files_sha256',capture.get('bag_sha256',{})).values()),
        same_run_evidence=witnesses,nodes=nodes,ground_z=ground_z,
        missing_original_evidence=missing+['ground/feet provider runtime dump and validated metric bound'],
        explicit_assumptions=['ground_z is an operator-declared base_link plane, not a measured road bound',
            'missing Fusion/Health parameters use the source defaults and must be reviewed',
            'new uncertainty contract stays empty; no metric B authorization'],
        original_condition_gate_satisfied=False)
    output.parent.mkdir(parents=True,exist_ok=True);output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--capture-dir',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);p.add_argument('--ground-z',type=float,required=True)
    a=p.parse_args();r=prepare(a.capture_dir,a.output,a.ground_z)
    print(json.dumps(dict(profile=str(a.output),qualification=r['qualification'],missing=r['missing_original_evidence'])));return 0


if __name__=='__main__':raise SystemExit(main())
