#!/usr/bin/env python3
"""Capture a run on Jaewon's CARLA host; --plan prints commands without running."""
import argparse
from datetime import datetime,timezone
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid
import yaml

from final_validation_core import sha

ROOT=Path(__file__).resolve().parents[1]
CASES={'s3_baseline':'s3_occlusion_only.yaml','s3_latest':'s3_occlusion_only.yaml',
       's2_45':'s2_parked_crossing_d4.5m.yaml','s2_8':'s2_parked_crossing.yaml',
       's2_14':'s2_parked_crossing_d14m.yaml','s7':'s7_consecutive_final_restart.yaml',
       's5_night':'s5_night_clear.yaml','s5_rain':'s5_day_rain.yaml',
       's5_night_rain':'s5_night_rain.yaml','s6_van':'s6_van.yaml',
       's6_bus':'s6_bus.yaml','f1':'s2_f1_camera_drop.yaml',
       's1':'s1_school_entry_r2.yaml','s2_r1':'s2_r1_town02.yaml','s2_r2':'s2_r2_town01.yaml'}
TOPICS=['/clock','/tf','/tf_static','/ego/state','/ego/camera/front/image_raw',
 '/ego/camera/front/camera_info','/ego/lidar/points','/perception/detections',
 '/perception/objects','/perception/fusion_status','/planning/zone_info','/planning/risk',
 '/planning/risk_status','/planning/uncertainty_status','/planning/aeb_status','/planning/aeb_ego_speed_normalization',
 '/planning/occluder_status','/planning/speed_requests','/control/target_speed','/control/cmd',
 '/control/metrics','/system/health','/system/mode','/system/supervisor_response_grace',
 '/system/estop','/system/reset',
 '/map/route','/map/zones','/map/static_obstacles','/sim/events','/sim/fault','/sim/gt/actors']
ROS2=[sys.executable,'-c','from ros2cli.cli import main; raise SystemExit(main())']


def stop(process):
    if process is None or process.poll() is not None:
        return
    for sig,timeout in ((signal.SIGINT,20),(signal.SIGTERM,10),(signal.SIGKILL,5)):
        try:
            os.killpg(process.pid,sig)
        except ProcessLookupError:
            return
        try:
            process.wait(timeout=timeout)
            return
        except subprocess.TimeoutExpired:
            pass
    raise RuntimeError('OWNED_PROCESS_DID_NOT_STOP')


def parser():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--case',choices=[*CASES,'custom'],required=True)
    p.add_argument('--scenario',type=Path,help='Required for custom S1/R1/R2 or reviewed grid YAML')
    p.add_argument('--method',choices=['proposed','aeb','fixed_slow'],default='proposed')
    p.add_argument('--profile',choices=['baseline','latest'])
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--carla-root',type=Path,required=True)
    p.add_argument('--domain',type=int,default=97)
    p.add_argument('--max-wall-seconds',type=int,default=1800)
    p.add_argument('--aeb-model',choices=['straight','swept'],default='swept')
    p.add_argument('--positive-clearance',choices=['true','false'],default='true')
    p.add_argument('--half',choices=['true','false'],default='false')
    p.add_argument('--realtime-rate',type=float,default=.1)
    p.add_argument('--creep-speed',type=float,default=1.)
    p.add_argument('--recovery-ticks',type=int,choices=range(1,6),default=5)
    p.add_argument('--lane-width',type=float,help='Default: 4.0 for R1/R2, otherwise 3.5')
    p.add_argument('--left-lanes',type=int,help='Default: 0 for S6 inner lane, otherwise 1')
    p.add_argument('--right-lanes',type=int,help='Default: 1 for S6 inner lane, otherwise 0')
    p.add_argument('--video',action='store_true')
    p.add_argument('--render-quality',choices=['Epic','Low','unknown'],default='unknown',help='Operator declaration, not an RPC verification')
    p.add_argument('--plan',action='store_true')
    return p


def commands(a):
    import math
    if a.case=='custom' and a.scenario is None:
        raise ValueError('CUSTOM_REQUIRES_SCENARIO')
    scenario=(a.scenario or ROOT/'scenarios'/CASES[a.case]).expanduser().resolve()
    if not scenario.is_file():raise ValueError('SCENARIO_MISSING:'+str(scenario))
    scene=yaml.safe_load(scenario.read_text())
    a.ego_lateral_offset=float(scene.get('route',{}).get('ego_offset',0.))
    inner=scene.get('id')=='S6' and scene.get('route',{}).get('lane_shift')==1
    if a.lane_width is None:a.lane_width=4.0 if scene.get('road_env') in ('R1','R2') else 3.5
    if a.left_lanes is None:a.left_lanes=0 if inner else 1
    if a.right_lanes is None:a.right_lanes=1 if inner else 0
    if (not math.isfinite(a.realtime_rate) or not 0<a.realtime_rate<=1
        or not math.isfinite(a.creep_speed) or not 0<=a.creep_speed<=3
        or not math.isfinite(a.lane_width) or not 2<=a.lane_width<=5
        or a.left_lanes<0 or a.right_lanes<0 or abs(a.ego_lateral_offset)>a.lane_width/2-1.
        or not 0<=a.domain<=232 or a.max_wall_seconds<1):
        raise ValueError('INVALID_CAPTURE_ARGUMENTS')
    if a.case=='custom' and a.scenario is None:
        raise ValueError('CUSTOM_REQUIRES_SCENARIO')
    scenario=(a.scenario or ROOT/'scenarios'/CASES[a.case]).expanduser().resolve()
    if not scenario.is_file():
        raise ValueError('SCENARIO_MISSING:'+str(scenario))
    latest=(a.profile or ('baseline' if a.case=='s3_baseline' else 'latest'))=='latest'
    launch=[*ROS2,'launch',str(ROOT/'src/pp_bringup/launch/presentation_trial.launch.py'),
        'mode:=carla','scenario:='+str(scenario),'method:='+a.method,'controller:=own',
        'p0_trial:=true','response_grace:=true','integration_recovery:=true',
        'ego_lateral_offset:='+str(a.ego_lateral_offset),'aeb_path_model:='+a.aeb_model,'positive_clearance:='+a.positive_clearance,
        'response_grace_recovery_ticks:='+str(a.recovery_ticks),'occlusion_creep:=true',
        'occlusion_creep_speed:='+str(a.creep_speed),'occluder_source:=lidar',
        'occlusion_preview:='+str(latest).lower(),'occlusion_envelope_tolerance:='+str(latest).lower(),
        'cap_guard_taper:='+('1.0' if latest else '0.0'),
        'carla_pythonapi:='+str(a.carla_root.expanduser().resolve()/'PythonAPI/carla'),
        'conf:=0.7','half:='+a.half,'realtime:=true','realtime_rate:='+str(a.realtime_rate),
        'lane_width:='+str(a.lane_width),'left_lanes:='+str(a.left_lanes),
        'right_lanes:='+str(a.right_lanes),'start_delay:=30.0','gt:=true','rviz:=false']
    out=a.output.expanduser().resolve()
    record=[*ROS2,'bag','record','-s','mcap','--qos-profile-overrides-path',
            str(ROOT/'scripts/final_capture_qos.yaml'),'-o',str(out/'bag'),*TOPICS]
    return scenario,latest,launch,record


def flatten_parameters(values, prefix=''):
    result={}
    for name,value in values.items():
        key=prefix+name
        if isinstance(value,dict):
            result.update(flatten_parameters(value,key+'.'))
        else:
            if key in result:
                raise ValueError('DUPLICATE_PARAMETER_NAME')
            result[key]=value
    return result


def required_parameter_nodes(a,launch=None):
    required={'carla_bridge','yolo_detector','zone_manager','supervisor','fusion_tracker','health_monitor'}
    if a.method=='proposed':
        required.add('risk_evaluator')
    if a.method=='aeb':required.add('aeb_baseline')
    if 'rule_stops:=true' in (launch if launch is not None else commands(a)[2]):
        required.add('rule_detector')
    return required


def verify_parameters(dumped,a,latest):
    required=required_parameter_nodes(a)
    if not required<=dumped.keys():
        return False
    if any(dumped[n].get('use_sim_time') is not True for n in ('fusion_tracker','health_monitor')):
        raise RuntimeError('LIVE_FUSION_HEALTH_CLOCK_DIFFERS')
    b,d,z,s=(dumped[n] for n in ('carla_bridge','yolo_detector','zone_manager','supervisor'))
    if (b.get('own.cap_guard_taper')!=(1. if latest else 0.)
        or b.get('scenario_file')!=str(commands(a)[0]) or b.get('controller')!='own'
        or b.get('carla_pythonapi')!=str(a.carla_root.expanduser().resolve()/'PythonAPI/carla')
        or b.get('wait_for_command') is not True or b.get('gt_visibility') is not True
        or b.get('realtime_rate')!=a.realtime_rate
        or d.get('conf')!=.7 or d.get('half')!=(a.half=='true')
        or z.get('occluder_source')!='lidar' or z.get('lane_width')!=a.lane_width
        or z.get('python_switch_interval_ms')!=1.
        or z.get('ego_lateral_offset')!=a.ego_lateral_offset
        or z.get('positive_clearance')!=(a.positive_clearance=='true')
        or z.get('left_lanes')!=a.left_lanes or z.get('right_lanes')!=a.right_lanes
        or s.get('response_grace_recovery_ticks')!=a.recovery_ticks
        or s.get('method')!=a.method):
        raise RuntimeError('LIVE_PARAMETERS_DIFFER_FROM_REQUEST')
    model=Path(d['model']).expanduser()
    expected=Path.home()/'pp_models/carla_c3_v1.pt'
    if not model.is_file() or sha(model)!=getattr(a,'_model_sha256',sha(expected)):
        raise RuntimeError('LIVE_MODEL_DIFFERS_FROM_DECLARED_C3')
    if a.method=='proposed':
        r=dumped['risk_evaluator']
        expected_r={'occlusion_preview_distance':40. if latest else 0.,
                    'occlusion_distance_tolerance':1. if latest else 0.,
                    'occlusion_creep_speed':a.creep_speed,'ego_lateral_offset':a.ego_lateral_offset,'lane_width':a.lane_width,
                    'left_lanes':a.left_lanes,'right_lanes':a.right_lanes}
        if any(r.get(k)!=v for k,v in expected_r.items()):
            raise RuntimeError('LIVE_RISK_PARAMETERS_DIFFER_FROM_REQUEST')
    if a.method=='aeb' and a.aeb_model=='swept' and dumped['aeb_baseline'].get('path_model')!='swept':raise RuntimeError('LIVE_AEB_MODEL_DIFFERS')
    return True


def run(a):
    scenario,latest,launch,record=commands(a)
    if a.plan:
        print(json.dumps(dict(scenario=str(scenario),launch=launch,record=record,
                              execution='plan_only_no_files_written'),indent=2))
        return 0
    out=a.output.expanduser().resolve()
    if out.exists():
        raise ValueError('CAPTURE_OUTPUT_EXISTS')
    if not (a.carla_root.expanduser()/'PythonAPI/carla').is_dir():
        raise ValueError('CARLA_PYTHONAPI_DIRECTORY_MISSING')
    model=Path.home()/'pp_models/carla_c3_v1.pt'
    model_hash=sha(model)
    runtime=json.loads((ROOT/'src/pp_bringup/config/final_validation_runtime.json').read_text())
    if model_hash!=runtime['model_sha256']:raise RuntimeError('MODEL_DOES_NOT_MATCH_FINAL_FREEZE')
    from pp_planning.lidar_occluder_core import PROJECTION_BACKEND
    if runtime['native_projection_required'] and PROJECTION_BACKEND!='native_verified':
        raise RuntimeError('BUILD_VERIFIED_NATIVE_PROJECTION_BEFORE_CARLA')
    a._model_sha256=model_hash
    env=dict(os.environ,ROS_DOMAIN_ID=str(a.domain),ROS_LOCALHOST_ONLY='1',
             PYTHONDONTWRITEBYTECODE='1',ROS_LOG_DIR=str(out/'ros_logs'))
    env['FASTRTPS_DEFAULT_PROFILES_FILE']=str(ROOT/'scripts/fastdds_local.xml')
    env['FASTDDS_DEFAULT_PROFILES_FILE']=env['FASTRTPS_DEFAULT_PROFILES_FILE']
    env['PYTHONPATH']=':'.join(str(x) for x in (ROOT/'src').iterdir() if (x/x.name).is_dir())+':'+env.get('PYTHONPATH','')
    discovery_env=dict(env)
    discovery_env.pop('ROS_LOG_DIR',None)
    nodes=subprocess.check_output([*ROS2,'node','list','--no-daemon'],env=discovery_env,text=True,timeout=15)
    if nodes.strip():
        raise RuntimeError('CAPTURE_DOMAIN_BUSY:'+nodes.strip())
    out.mkdir(parents=True)
    run_id=uuid.uuid4().hex
    timing_enabled = bool(env.get('TROY_PIPELINE_TIMING_DIR'))
    if timing_enabled:
        (out/'pipeline_timing').mkdir()
        env['TROY_PIPELINE_TIMING_DIR'] = str(out/'pipeline_timing')
    env.update(TROY_EVALUATION_CAPTURE_DIR=str(out),TROY_EVALUATION_RUN_ID=run_id)
    (out/'scenario.yaml').write_bytes(scenario.read_bytes())
    manifest=dict(schema='troy.final.carla.v2',run_id=run_id,case=a.case,method=a.method,origin='carla',
        profile='latest' if latest else 'baseline',status='prepared',
        started_utc=datetime.now(timezone.utc).isoformat(),repo=str(ROOT),
        head=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        status_before=subprocess.check_output(['git','status','--porcelain=v1'],cwd=ROOT,text=True),
        model_sha256=model_hash,scenario_sha256=sha(scenario),launch_command=launch,record_command=record,
        parameters_verified=False,parameter_dumps_sha256={},rule_model_sha256=None,
        bag_sha256=None,bridge_receipt_sha256=None,
        pipeline_timing=dict(enabled=timing_enabled,directory='pipeline_timing' if timing_enabled else None,
            clock='monotonic_ns',scope='local-host spans; nested and parallel stages must not be summed'),
        capture_settings=dict(ego_lateral_offset=a.ego_lateral_offset,aeb_model=a.aeb_model,positive_clearance=a.positive_clearance=='true',profile='latest' if latest else 'baseline',half=a.half=='true',
            lane_width=a.lane_width,left_lanes=a.left_lanes,right_lanes=a.right_lanes,
            creep_speed=a.creep_speed,recovery_ticks=a.recovery_ticks,realtime_rate=a.realtime_rate,
            render_quality_declared=a.render_quality,render_quality_RPC_verified=None),
        source_sha256={str(f.relative_to(ROOT)):sha(f) for base in ('src','scripts')
          for f in (ROOT/base).rglob('*') if f.is_file() and f.suffix in ('.py','.yaml','.json','.xml','.c','.h')
          and not any(x in f.parts for x in ('__pycache__','egg-info'))},
        evaluation_only='Bridge geometry is written to disk after control apply; never used as planning input.')
    def save():
        (out/'capture.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
    save();rec=stack=None;success=False
    try:
        with (out/'record.log').open('w') as rl,(out/'launch.log').open('w') as ll:
            rec=subprocess.Popen(record,cwd=ROOT,env=env,stdout=rl,stderr=subprocess.STDOUT,start_new_session=True)
            time.sleep(3)
            if rec.poll() is not None:
                raise RuntimeError('RECORDER_EXITED')
            stack=subprocess.Popen(launch,cwd=ROOT,env=env,stdout=ll,stderr=subprocess.STDOUT,start_new_session=True)
            manifest['status']='running';save()
            deadline=time.monotonic()+a.max_wall_seconds
            dumped={}
            required=sorted(required_parameter_nodes(a,launch))
            while stack.poll() is None and time.monotonic()<deadline:
                for node in required:
                    if node in dumped:
                        continue
                    r=subprocess.run([*ROS2,'param','dump','/'+node],env=env,capture_output=True,text=True,timeout=12)
                    if r.returncode==0 and 'ros__parameters' in r.stdout:
                        values=yaml.safe_load(r.stdout)
                        dumped[node]=flatten_parameters(next(iter(values.values()))['ros__parameters'])
                        (out/(node+'.yaml')).write_text(r.stdout)
                        manifest['parameter_dumps_sha256'][node+'.yaml']=sha(out/(node+'.yaml'))
                if not manifest['parameters_verified'] and verify_parameters(dumped,a,latest):
                    if 'rule_detector' in dumped:
                        rule_model=Path(dumped['rule_detector']['model']).expanduser()
                        if not rule_model.is_file():raise RuntimeError('LIVE_RULE_MODEL_UNAVAILABLE')
                        manifest['rule_model_sha256']=sha(rule_model)
                        manifest['live_rule_detector_parameters']=dumped['rule_detector']
                    manifest['parameters_verified']=True
                    manifest['live_condition_parameters']={
                        'detector':{k:dumped['yolo_detector'].get(k) for k in ('conf','half')},
                        'zone':{k:dumped['zone_manager'].get(k) for k in ('lane_width','left_lanes','right_lanes','occluder_source')},
                        'bridge':{k:v for k,v in dumped['carla_bridge'].items() if k.startswith('own.') or k in ('controller','realtime_rate','wait_for_command')},
                        'recovery_ticks':dumped['supervisor'].get('response_grace_recovery_ticks')}
                    save()
                if rec.poll() is not None:
                    raise RuntimeError('RECORDER_EXITED_DURING_RUN')
                time.sleep(.2)
            if stack.poll() is None:
                raise RuntimeError('RUN_WALL_TIMEOUT')
            manifest['launch_exit_code']=stack.returncode
            if stack.returncode:
                raise RuntimeError('STACK_EXITED:'+str(stack.returncode))
            if not manifest['parameters_verified']:
                raise RuntimeError('LIVE_PARAMETERS_NOT_CAPTURED')
            success=True
    except BaseException as error:
        manifest.update(status='incomplete',error=type(error).__name__+': '+str(error))
    finally:
        for process in (stack,rec):
            try:
                stop(process)
            except Exception as error:
                manifest['cleanup_error']=str(error);success=False
        manifest['recorder_exit_code']=rec.returncode if rec else None
        if rec and rec.returncode not in (0,-2,130):
            manifest['recorder_error']='RECORDER_DID_NOT_FINALIZE_CLEANLY';success=False
        manifest['finished_utc']=datetime.now(timezone.utc).isoformat()
        manifest['bag_sha256']={p.name:sha(p) for p in sorted((out/'bag').glob('*')) if p.suffix in ('.mcap','.db3')}
        receipts=out/'bridge_evaluation.jsonl'
        manifest['bridge_receipt_sha256']=sha(receipts) if receipts.exists() else None
        if success:
            manifest['status']='recorded_pending_evaluation'
        save()
    if manifest['bag_sha256']:
        try:
            from evaluate_final_carla_capture import evaluate
            report=evaluate(out,out/'evaluation',a.video)
            manifest['evaluation']='evaluation/summary.json'
            if report.get('video_error'):
                success=False;manifest['video_error']=report['video_error']
            if not report.get('geometry_metadata') or report['geometry_missing_ticks']:
                success=False;manifest['evaluation_error']='INCOMPLETE_GEOMETRY_RECEIPTS'
        except Exception as error:
            success=False;manifest['evaluation_error']=type(error).__name__+': '+str(error)
    else:
        success=False;manifest['evaluation_error']='NO_FINALIZED_BAG'
    manifest['status']='captured_requires_scenario_review' if success else 'incomplete'
    save()
    print('CARLA_CAPTURE',manifest['status'],out)
    return 0 if success else 2


def main():
    try:
        return run(parser().parse_args())
    except Exception as error:
        print(type(error).__name__+': '+str(error),file=sys.stderr)
        return 2


if __name__=='__main__':
    raise SystemExit(main())
