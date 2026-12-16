#!/usr/bin/env python3
"""Prepare or record a NEW AEB14 run; never relabel it as the old 273054-273070 run.

Run externally against the isolated workspace prepared by prepare_aeb14_workspace.py.
The --execute option requires an existing CARLA/ROS/C3 environment. --prepare-only
writes exact commands and configuration, without starting ROS or claiming a run.
"""
import argparse
from datetime import datetime,timezone
import hashlib,json,os
from pathlib import Path
import signal,subprocess,time,shutil
import yaml
from prepare_aeb14_workspace import CONTROL,TRIAL

TOPICS=['/clock','/tf','/tf_static','/ego/camera/front/image_raw','/ego/camera/front/camera_info',
 '/ego/lidar/points','/perception/detections','/ego/state','/map/route','/map/zones','/map/static_obstacles',
 '/planning/zone_info','/perception/objects','/perception/fusion_status',
 '/planning/aeb_status','/planning/speed_requests','/control/target_speed','/system/mode',
 '/sim/events','/sim/gt/actors']
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--repo',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--workspace-manifest',type=Path,required=True);p.add_argument('--run-id')
    p.add_argument('--domain',type=int,default=42);p.add_argument('--max-wall-seconds',type=int,default=1200)
    p.add_argument('--execute',action='store_true');p.add_argument('--prepare-only',action='store_true')
    a=p.parse_args();repo=a.repo.resolve();out=a.output.resolve();out.mkdir(parents=True,exist_ok=False)
    wm=json.loads(a.workspace_manifest.read_text())
    shutil.copy2(a.workspace_manifest,out/'workspace.json')
    if wm['control_commit']!=CONTROL or wm['trial_commit']!=TRIAL:raise ValueError('WRONG_WORKSPACE_VERSION')
    if subprocess.check_output(['git','rev-parse','HEAD'],cwd=repo,text=True).strip()!=TRIAL:raise ValueError('TRIAL_HEAD_CHANGED')
    for f,h in wm['control_sources_sha256'].items():
        if sha(repo/f)!=h:raise ValueError('CONTROL_PROVIDER_CHANGED:'+f)
    trial_manifest=json.loads(subprocess.check_output(['git','show',TRIAL+':results/recorded_replay_20261112/source_manifest.json'],cwd=repo))
    for f,h in trial_manifest['source_sha256'].items():
        if f.startswith(('src/pp_planning/pp_planning/','src/pp_tracking/pp_tracking/','src/pp_safety/pp_safety/')) and sha(repo/f)!=h:
            raise ValueError('TRIAL_NODE_CHANGED:'+f)
    run=a.run_id or 'A14_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
    scenario=yaml.safe_load((repo/'scenarios/s2_parked_crossing.yaml').read_text());scenario['pedestrian']['trigger_distance']=14.
    scenario_file=out/'s2_parked_crossing_d14m.yaml';scenario_file.write_text(yaml.safe_dump(scenario,sort_keys=False))
    record=['ros2','bag','record','-s','mcap','-o',str(out/'bag'),*TOPICS]
    launch=['bash','scripts/run_presentation_trial.sh','mode:=carla','method:=aeb','occluder_source:=map',
        'scenario:='+str(scenario_file),'controller:=own','p0_trial:=true','response_grace:=true',
        'integration_recovery:=true','occlusion_creep:=false','realtime:=true','realtime_rate:=0.1',
        'start_delay:=15.0','exit_with_bridge:=true','gt:=true']
    manifest=dict(schema='troy.aeb14.capture.v1',run_id=run,status='prepared_not_recorded',
        prepared_at_utc=datetime.now(timezone.utc).isoformat(),control_commit=CONTROL,trial_commit=TRIAL,
        ROS_DOMAIN_ID=a.domain,topics=TOPICS,scenario_sha256=sha(scenario_file),record_command=record,launch_command=launch,
        configuration_sha256={f:sha(repo/f) for f in ['src/pp_bringup/config/sensors.yaml','src/pp_bringup/config/detection.yaml','src/pp_bringup/config/bridge.yaml']},
        control_sources_sha256=wm['control_sources_sha256'],trial_node_sources_sha256={f:h for f,h in trial_manifest['source_sha256'].items() if f.startswith('src/')},
        original_audit_verdict_updated=False,recording_started=False)
    def save():(out/'capture_manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
    save()
    if not a.execute:print('AEB14_PREPARED_ONLY',out/'capture_manifest.json');return 0
    if a.prepare_only:raise ValueError('CHOOSE_PREPARE_ONLY_OR_EXECUTE')
    model=Path(yaml.safe_load((repo/'src/pp_bringup/config/detection.yaml').read_text())['yolo_detector']['ros__parameters']['model']).expanduser()
    if not model.is_file():raise ValueError('RECORDED_C3_MODEL_MISSING:'+str(model))
    manifest['detector_weights_sha256']=sha(model)
    env=dict(os.environ,ROS_DOMAIN_ID=str(a.domain),ROS_LOCALHOST_ONLY='1')
    # Refuse an already running stack in this domain; parameter evidence must
    # come from the stack started below, rather than an unrelated publisher.
    nodes=subprocess.check_output(['ros2','node','list','--no-daemon'],env=env,text=True,timeout=20)
    if any(n in nodes for n in ['/carla_bridge','/fusion_tracker','/aeb_baseline']):raise ValueError('CAPTURE_DOMAIN_ALREADY_IN_USE')
    rec=stack=None
    try:
        with (out/'record.log').open('w') as rl,(out/'launch.log').open('w') as ll:
            rec=subprocess.Popen(record,cwd=repo,env=env,stdout=rl,stderr=subprocess.STDOUT,start_new_session=True)
            time.sleep(3)
            if rec.poll() is not None:raise ValueError('RECORDER_EXITED_BEFORE_LAUNCH')
            stack=subprocess.Popen(launch,cwd=repo,env=env,stdout=ll,stderr=subprocess.STDOUT,start_new_session=True)
            manifest.update(status='recording',recording_started=True,recording_started_at_utc=datetime.now(timezone.utc).isoformat());save()
            deadline=time.monotonic()+a.max_wall_seconds;dumped=False
            while stack.poll() is None and time.monotonic()<deadline:
                if not dumped:
                    r=subprocess.run(['ros2','param','dump','/carla_bridge'],env=env,capture_output=True,text=True,timeout=10)
                    if r.returncode==0 and 'ros__parameters' in r.stdout:
                        (out/'carla_bridge.params.yaml').write_text(r.stdout);dumped=True
                time.sleep(.5)
            if stack.poll() is None:raise ValueError('CAPTURE_WALL_TIMEOUT')
            manifest['launch_exit_code']=stack.returncode
            if stack.returncode!=0:raise ValueError('CARLA_STACK_EXITED_WITH_ERROR:'+str(stack.returncode))
            if not dumped:raise ValueError('LIVE_BRIDGE_PARAMETER_EVIDENCE_NOT_CAPTURED')
    except BaseException as e:
        manifest.update(status='capture_incomplete',error=type(e).__name__+':'+str(e))
        raise
    finally:
        for proc in [stack,rec]:
            if proc is not None and proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try:proc.wait(timeout=30)
                except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=10)
        manifest['recording_finished_at_utc']=datetime.now(timezone.utc).isoformat()
        manifest['bag_files_sha256']={p.name:sha(p) for p in (out/'bag').glob('*.mcap')}
        manifest['live_sensor_parameters_sha256']=sha(out/'carla_bridge.params.yaml') if (out/'carla_bridge.params.yaml').exists() else None
        metadata=out/'bag/metadata.yaml'
        counts={}
        if metadata.exists():
            info=yaml.safe_load(metadata.read_text())['rosbag2_bagfile_information']
            counts={v['topic_metadata']['name']:v['message_count'] for v in info['topics_with_message_count']}
        manifest['recorded_topic_counts']=counts
        required=TOPICS[:12]+['/sim/gt/actors']
        manifest['missing_recorded_inputs']=[t for t in required if counts.get(t,0)==0]
        if manifest['status']=='recording':
            manifest['status']='capture_incomplete' if manifest['missing_recorded_inputs'] else 'recorded_pending_replay'
        save()
    print('AEB14_CAPTURE_RESULT',manifest['status'],out/'capture_manifest.json')
    return 0 if manifest['status']=='recorded_pending_replay' else 2
if __name__=='__main__':raise SystemExit(main())
