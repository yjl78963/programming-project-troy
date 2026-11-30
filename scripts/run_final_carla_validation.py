#!/usr/bin/env python3
"""Capture one real closed-loop run, including live parameters and evaluation-only RPC metadata."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import yaml

ROOT = Path(__file__).resolve().parents[1]
TOPICS = ['/clock', '/tf', '/tf_static', '/ego/state', '/ego/camera/front/image_raw',
 '/ego/camera/front/camera_info', '/ego/lidar/points', '/perception/detections',
 '/perception/objects', '/perception/fusion_status', '/planning/zone_info', '/planning/risk',
 '/planning/risk_status', '/planning/speed_requests', '/control/target_speed', '/control/cmd',
 '/control/metrics', '/system/health', '/system/mode', '/map/route', '/map/zones',
 '/map/static_obstacles', '/sim/events', '/sim/gt/actors']
sha = lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest()


def stop(process):
    if process is None or process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=20)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def rpc_metadata():
    import carla
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(5.)
    world = client.get_world()
    def vector(v):
        return dict(x=v.x, y=v.y, z=v.z)
    boxes, physics = {}, {}
    for actor in world.get_actors():
        if not actor.type_id.startswith(('vehicle.', 'walker.')):
            continue
        bb = actor.bounding_box
        boxes[str(actor.id)] = dict(type_id=actor.type_id, role=actor.attributes.get('role_name'),
            extent=vector(bb.extent), location=vector(bb.location),
            rotation=dict(yaw=bb.rotation.yaw, pitch=bb.rotation.pitch, roll=bb.rotation.roll))
        if actor.attributes.get('role_name') == 'ego':
            pc = actor.get_physics_control()
            physics[str(actor.id)] = dict(mass=pc.mass, drag_coefficient=pc.drag_coefficient,
                center_of_mass=vector(pc.center_of_mass), max_rpm=pc.max_rpm,
                moi=pc.moi, damping_rate_full_throttle=pc.damping_rate_full_throttle,
                damping_rate_zero_throttle_clutch_engaged=pc.damping_rate_zero_throttle_clutch_engaged,
                wheels=[dict(tire_friction=w.tire_friction, damping_rate=w.damping_rate,
                    max_steer_angle=w.max_steer_angle, radius=w.radius,
                    max_brake_torque=w.max_brake_torque, position=vector(w.position)) for w in pc.wheels])
    weather = world.get_weather()
    settings = world.get_settings()
    return dict(server_version=client.get_server_version(), map=world.get_map().name,
        frame=world.get_snapshot().frame, boxes=boxes, ego_physics=physics,
        weather={k:getattr(weather,k) for k in ('cloudiness','precipitation','precipitation_deposits',
            'wind_intensity','sun_azimuth_angle','sun_altitude_angle','fog_density','fog_distance','wetness')},
        world_settings=dict(synchronous_mode=settings.synchronous_mode,
            fixed_delta_seconds=settings.fixed_delta_seconds, no_rendering_mode=settings.no_rendering_mode))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--case', choices=['s3_baseline','s3_latest','s2_45','s2_8','s2_14','s7'], required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--carla-root', type=Path, required=True)
    p.add_argument('--domain', type=int, default=97)
    p.add_argument('--max-wall-seconds', type=int, default=1000)
    a = p.parse_args()
    out = a.output.resolve(); out.mkdir(parents=True, exist_ok=False)
    name = {'s3_baseline':'s3_occlusion_only.yaml','s3_latest':'s3_occlusion_only.yaml',
        's2_45':'s2_parked_crossing_d4.5m.yaml','s2_8':'s2_parked_crossing.yaml',
        's2_14':'s2_parked_crossing_d14m.yaml','s7':'s7_consecutive.yaml'}[a.case]
    latest = a.case != 's3_baseline'
    env = dict(os.environ, ROS_DOMAIN_ID=str(a.domain), ROS_LOCALHOST_ONLY='1', PYTHONDONTWRITEBYTECODE='1')
    env['ROS_LOG_DIR'] = str(out/'ros_logs')
    env['FASTRTPS_DEFAULT_PROFILES_FILE'] = str(ROOT/'scripts/fastdds_local.xml')
    env['PYTHONPATH'] = ':'.join(str(x) for x in (ROOT/'src').iterdir() if (x/x.name).is_dir()) + ':' + env.get('PYTHONPATH','')
    launch = [sys.executable, '-c', 'from ros2cli.cli import main; main()', 'launch',
        str(ROOT/'src/pp_bringup/launch/presentation_trial.launch.py'), 'mode:=carla',
        'scenario:='+str(ROOT/'scenarios'/name), 'method:=proposed','controller:=own',
        'p0_trial:=true','response_grace:=true','integration_recovery:=true','occlusion_creep:=true',
        'occlusion_creep_speed:=1.0','occluder_source:=lidar',
        'occlusion_preview:='+str(latest).lower(), 'occlusion_envelope_tolerance:='+str(latest).lower(),
        'cap_guard_taper:='+('1.0' if latest else '0.0'),
        'carla_pythonapi:='+str(a.carla_root.resolve()/'PythonAPI/carla'),
        'conf:=0.7','half:=false','realtime:=true','realtime_rate:=0.1',
        'start_delay:=15.0','gt:=true','rviz:=false']
    record = ['ros2','bag','record','-s','mcap','-o',str(out/'bag'),*TOPICS]
    manifest = dict(schema='troy.final.carla.v1', case=a.case, origin='carla', status='prepared',
        started_utc=datetime.now(timezone.utc).isoformat(), repo=str(ROOT),
        head=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        status_before=subprocess.check_output(['git','status','--porcelain=v1'],cwd=ROOT,text=True),
        model_sha256=sha(Path.home()/'pp_models/carla_c3_v1.pt'),
        scenario_sha256=sha(ROOT/'scenarios'/name), launch_command=launch, record_command=record,
        source_sha256={str(f.relative_to(ROOT)):sha(f) for base in ('src','scripts')
            for f in (ROOT/base).rglob('*') if f.is_file() and f.suffix in ('.py','.yaml','.json','.xml')
            and not any(x in f.parts for x in ('__pycache__','egg-info'))},
        GT_usage='Recorded and RPC-read for offline evaluation only; never fed to decision nodes',
        paths=dict(bag=str(out/'bag'),csv=str(out/'ticks.csv'),events=str(out/'events.json'),
            video=str(out/'camera.mp4')), parameters_verified=False)
    def save():
        (out/'capture.json').write_text(json.dumps(manifest,indent=2)+'\n')
    save()
    rec = stack = None
    try:
        # RPC only reads server state. No world tick/vehicle control is issued here.
        manifest['server_before'] = rpc_metadata(); save()
        nodes=subprocess.check_output(['ros2','node','list','--no-daemon'],env=env,text=True,timeout=15)
        if any(x in nodes for x in ('/carla_bridge','/risk_evaluator','/supervisor')):
            raise RuntimeError('CAPTURE_DOMAIN_BUSY')
        with (out/'record.log').open('w') as rl, (out/'launch.log').open('w') as ll:
            rec=subprocess.Popen(record,cwd=ROOT,env=env,stdout=rl,stderr=subprocess.STDOUT,start_new_session=True)
            time.sleep(3)
            if rec.poll() is not None: raise RuntimeError('RECORDER_EXITED')
            stack=subprocess.Popen(launch,cwd=ROOT,env=env,stdout=ll,stderr=subprocess.STDOUT,start_new_session=True)
            manifest['status']='running'; save()
            deadline=time.monotonic()+a.max_wall_seconds
            dumped={}
            while stack.poll() is None and time.monotonic()<deadline:
                for node in ('carla_bridge','risk_evaluator','yolo_detector'):
                    if node in dumped: continue
                    r=subprocess.run(['ros2','param','dump','/'+node],env=env,capture_output=True,text=True,timeout=12)
                    if r.returncode==0 and 'ros__parameters' in r.stdout:
                        data=yaml.safe_load(r.stdout)
                        dumped[node]=next(iter(data.values()))['ros__parameters']
                        (out/(node+'.yaml')).write_text(r.stdout)
                if len(dumped)==3 and not manifest['parameters_verified']:
                    b,r,d=(dumped[k] for k in ('carla_bridge','risk_evaluator','yolo_detector'))
                    expected={'occlusion_preview_distance':40. if latest else 0.,
                        'occlusion_distance_tolerance':1. if latest else 0.,'occlusion_creep_speed':1.}
                    if any(r.get(k)!=v for k,v in expected.items()) or b.get('own.cap_guard_taper')!=(1. if latest else 0.) or d.get('conf')!=.7 or d.get('half') is not False:
                        raise RuntimeError('LIVE_PARAMETERS_DIFFER_FROM_REQUEST')
                    meta=rpc_metadata()
                    if not meta['ego_physics']: raise RuntimeError('EGO_PHYSICS_NOT_CAPTURED')
                    (out/'geometry.json').write_text(json.dumps(meta,indent=2)+'\n')
                    manifest['parameters_verified']=True; save()
                if rec.poll() is not None: raise RuntimeError('RECORDER_EXITED_DURING_RUN')
                time.sleep(.5)
            if stack.poll() is None: raise RuntimeError('RUN_WALL_TIMEOUT')
            manifest['launch_exit_code']=stack.returncode
            if stack.returncode: raise RuntimeError('STACK_EXITED:'+str(stack.returncode))
            if not manifest['parameters_verified']: raise RuntimeError('LIVE_PARAMETERS_NOT_CAPTURED')
            manifest['status']='recorded_pending_evaluation'
    except BaseException as error:
        manifest.update(status='incomplete',error=type(error).__name__+': '+str(error))
        raise
    finally:
        stop(stack); stop(rec)
        manifest['finished_utc']=datetime.now(timezone.utc).isoformat()
        manifest['bag_sha256']={f.name:sha(f) for f in (out/'bag').glob('*.mcap')}
        save()
    print('CARLA_CAPTURE', manifest['status'],out,flush=True)


if __name__=='__main__': main()
