#!/usr/bin/env python3
"""Run source/native checks, core regressions and optional actual ROS synthetic suites."""
import argparse
import ast
import json
import os
from pathlib import Path
import subprocess
import sys
import time
from run_final_matrix import ROOT,source_hashes

def run(output,skip_ros=False):
    output=Path(output).resolve()
    if output.exists():raise ValueError('CHECK_OUTPUT_EXISTS')
    output.mkdir(parents=True)
    env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',ROS_DOMAIN_ID='95',ROS_LOCALHOST_ONLY='1',OPENBLAS_NUM_THREADS='1')
    env['PYTHONPATH']=':'.join(str(p) for p in (ROOT/'src').iterdir() if (p/p.name).is_dir())+':'+str(ROOT/'scripts')+':'+env.get('PYTHONPATH','')
    before=source_hashes();checks=[];started=time.monotonic()
    def check(name,command):
        result=subprocess.run(command,cwd=ROOT,env=env,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
        (output/(name+'.log')).write_text(result.stdout)
        checks.append(dict(name=name,command=command,returncode=result.returncode,log=name+'.log'))
        print('FINAL_CHECK',name,'passed' if result.returncode==0 else 'FAILED',flush=True)
        if result.returncode:raise RuntimeError('CHECK_FAILED:'+name)
    status='passed';error=None
    try:
        for name in before:
            if name.endswith('.py'):ast.parse((ROOT/name).read_text(),filename=name)
        check('scope_audit',[sys.executable,'-B','scripts/audit_final_scope.py','--output',str(output/'scope_audit.json')])
        check('diff_whitespace',['git','diff','--check'])
        check('native_projection',[sys.executable,'-B','-c',
            "from pp_planning.lidar_occluder_core import PROJECTION_BACKEND; print(PROJECTION_BACKEND); assert PROJECTION_BACKEND=='native_verified'"])
        for package in ('pp_planning','pp_tracking','pp_safety'):
            check(package+'_unit',[sys.executable,'-B','-m','unittest','discover','-s',str(ROOT/'src'/package/'test'),'-v'])
        for script in ('check_detection_metrics.py','check_driving_metrics.py','check_detection_bag.py'):
            check(script.replace('.py',''),[sys.executable,'-B','scripts/'+script,'--output-root',str(output/'evaluation_checks')])
        for pattern in ('test_final*.py','test_s1_stop.py','test_s3_motion.py','test_yield_sequence.py'):
            check(pattern.replace('*','all').replace('.py',''),[sys.executable,'-B','-m','unittest','discover','-s','scripts','-p',pattern,'-v'])
        check('sensor_criteria',[sys.executable,'-B','scripts/check_full_sensor_criteria.py'])
        if not skip_ros:
            for name,script in [('s1_ROS','check_s1_lidar_ros.py'),('zone_deadline_ROS','check_zone_deadline_ros.py'),('yield_restart_ROS','check_yield_restart_ros.py'),('followup_ROS','check_followup_ros.py'),('recovery5_ROS','check_response_recovery_ros.py')]:
                check(name,[sys.executable,'-B','scripts/'+script,'--output',str(output/(name+'.json'))])
        if source_hashes()!=before:raise ValueError('SOURCE_CHANGED_DURING_CHECKS')
    except Exception as failure:
        status='failed';error=str(failure)
    result=dict(schema='troy.final.local.validation.v1',status=status,error=error,checks=checks,
        source_sha256=before,elapsed_s=time.monotonic()-started,ROS_suites_executed=not skip_ros,
        synthetic_ROS_inputs=True,CARLA_closed_loop_run=False,scenario_passed=None)
    (output/'validation.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    return result

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--skip-ros',action='store_true');a=p.parse_args()
    return 0 if run(a.output,a.skip_ros)['status']=='passed' else 1

if __name__=='__main__':raise SystemExit(main())
