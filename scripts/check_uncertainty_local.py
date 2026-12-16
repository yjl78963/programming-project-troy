#!/usr/bin/env python3
"""Run applicable pure-Python checks and explicitly list unavailable ROS/Humble checks."""
import argparse
from datetime import datetime,timezone,timedelta
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import unittest

ROOT=Path(__file__).resolve().parents[1]
for name in ('pp_tracking','pp_planning','pp_safety','pp_integration'):
    sys.path.insert(0,str(ROOT/'src'/name))
sys.path.insert(0,str(ROOT/'scripts'))


def flatten(suite):
    for item in suite:
        if isinstance(item,unittest.TestSuite):yield from flatten(item)
        else:yield item


def run(output):
    if output.exists():raise ValueError('OUTPUT_EXISTS')
    output.mkdir(parents=True);excluded=[];groups=[]
    has_ros=importlib.util.find_spec('rclpy') is not None
    def check(name,start,pattern,top=None):
        loader=unittest.TestLoader();suite=loader.discover(str(start),pattern=pattern,top_level_dir=str(top) if top else None)
        selected=[]
        for test in flatten(suite):
            identity=test.id();reason=None
            if not has_ros and ('test_fusion_xyz_decode' in identity or '.SerializedBagTests.' in identity
                                or identity.startswith('test_final_sensor_support.BagTests.')):
                reason='ROS2/CDR runtime not installed'
            if sys.version_info>=(3,12) and identity.endswith((
                    'BatchProjectionTests.test_exact_projected_coordinates_and_signed_zero_duplicates',
                    'BatchProjectionTests.test_arbitrary_rotations_match_projected_float_bits')):
                reason='Direct batch equivalence targets Python3.10 ordered sum; production selects scalar fallback on >=3.12'
            if reason:excluded.append(dict(test=identity,reason=reason))
            else:selected.append(test)
        with (output/(name+'.log')).open('w') as log:
            result=unittest.TextTestRunner(stream=log,verbosity=2).run(unittest.TestSuite(selected))
        groups.append(dict(name=name,tests=result.testsRun,failures=len(result.failures),errors=len(result.errors),
                           skipped=len(result.skipped),passed=result.wasSuccessful()))
        print(name,groups[-1],flush=True)
    for package in ('pp_planning','pp_tracking','pp_safety'):
        check(package,ROOT/'src'/package/'test','test_*.py')
    for pattern in ('test_uncertainty_replay.py','test_final_carla_capture.py','test_final_sensor_support.py','test_final_rules13.py'):
        check(pattern[:-3],ROOT/'scripts',pattern)
    proc=subprocess.run([sys.executable,'-B','scripts/check_rule_stop_core.py'],cwd=ROOT,text=True,
                        stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
    (output/'rule_core.log').write_text(proc.stdout)
    groups.append(dict(name='rule_stop_core',checks=proc.stdout.count('PASS '),passed=proc.returncode==0))
    files=[p for prefix in ('src/pp_tracking','src/pp_planning','src/pp_safety','src/pp_integration','src/pp_bringup/config')
           for p in (ROOT/prefix).rglob('*') if p.is_file() and p.suffix in ('.py','.yaml','.c')]
    files+=list((ROOT/'scripts').glob('*uncertain*.py'))
    files+=[ROOT/'scripts'/name for name in ('run_final_carla_validation.py','evaluate_final_carla_capture.py',
             'run_rule_capture.py','check_hold_pipeline_ros.py','analyze_rules15_support.py')]
    hashes={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    result=dict(schema='troy.rules15.local-checks.v1',checked_at_kst=datetime.now(timezone(timedelta(hours=9))).isoformat(),
        python=sys.version,applicable_checks_passed=all(g['passed'] for g in groups),groups=groups,
        excluded_tests=excluded,source_sha256=hashes,ROS_available=has_ros,
        actual_ROS_pipeline_run=False,raw_sensor_replay_runs=0,new_CARLA_runs=0,
        scenario_passed=None,full_pipeline_50ms_verified=False)
    (output/'validation.json').write_text(json.dumps(result,indent=2)+'\n');return result


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    return 0 if run(a.output)['applicable_checks_passed'] else 1


if __name__=='__main__':raise SystemExit(main())
