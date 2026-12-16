#!/usr/bin/env python3
"""Actual Risk/Zone/Health/Supervisor protection checks for experimental creep speeds."""
import argparse
import importlib.util
import json
from pathlib import Path
import subprocess
import tempfile
from unittest.mock import patch
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from rclpy.parameter import Parameter
from pp_planning.presentation_creep_risk import PresentationCreepRisk
import check_presentation_ros as P


def launch_cases():
    path = P.ROOT/'src/pp_bringup/launch/presentation_trial.launch.py'
    spec = importlib.util.spec_from_file_location('creep_launch', path)
    trial = importlib.util.module_from_spec(spec); spec.loader.exec_module(trial)
    with tempfile.TemporaryDirectory() as temporary:
        source = Path(temporary)/'integ.launch.py'
        source.write_bytes(subprocess.check_output(['git', 'show',
            'aa6f5fae3082b3b33dc98022035066c6d2d7b0a5:src/pp_bringup/launch/integ.launch.py'], cwd=P.ROOT))
        control = trial.load_control(source)
        cases = []
        for enabled, speed in (('false','3.'), ('true','1.'), ('true','1.5'), ('true','2.'), ('true','3.')):
            context = LaunchContext()
            for entity in control.generate_launch_description().entities:
                if isinstance(entity, DeclareLaunchArgument): entity.execute(context)
            context.launch_configurations.update(mode='carla', p0_trial='true', dds_profile='none',
                occlusion_creep=enabled, occlusion_creep_speed=speed)
            with patch.object(trial, 'Node', lambda *a, **kw:kw):
                actions = control._pipeline(context)
            risk = next(a for a in actions if isinstance(a,dict) and a.get('name')=='risk_evaluator')
            if enabled=='true':
                parameters = {k:v for d in risk['parameters'] if isinstance(d,dict) for k,v in d.items()}
                assert parameters['occlusion_creep_speed']==float(speed)
            else:
                assert 'pp_planning.presentation_creep_risk' not in risk.get('arguments',[])
            cases.append(dict(enabled=enabled, speed=speed, status='passed'))
        for method in ('proposed', 'aeb'):
            for recovery in ('1', '5'):
                context.launch_configurations.update(method=method, response_grace='true',
                    response_grace_recovery_ticks=recovery, occlusion_creep_speed='1.')
                with patch.object(trial, 'Node', lambda *a, **kw:kw):
                    actions = control._pipeline(context)
                supervisor = next(a for a in actions if isinstance(a,dict) and a.get('name')=='supervisor')
                params = {k:v for d in supervisor['parameters'] if isinstance(d,dict) for k,v in d.items()}
                assert params['response_grace_recovery_ticks']==int(recovery)
                cases.append(dict(method=method, recovery_ticks=int(recovery), status='passed'))
        for recovery, enabled in (('0','true'), ('6','true'), ('5','false')):
            context.launch_configurations.update(response_grace_recovery_ticks=recovery,response_grace=enabled)
            try: control._pipeline(context)
            except RuntimeError: pass
            else: raise AssertionError('Invalid recovery policy accepted')
        context.launch_configurations.update(response_grace_recovery_ticks='1',response_grace='false')
        for speed in ('nan', 'inf', '-.1', '3.01'):
            context.launch_configurations['occlusion_creep_speed']=speed
            try: control._pipeline(context)
            except RuntimeError: pass
            else: raise AssertionError('Invalid launch speed accepted: '+speed)
        return cases


def run():
    launch = launch_cases(); cases=[]
    for speed in (1., 1.5, 2., 3.):
        for case in ('cap', 'above', 'child', 'missing', 'blocked', 'sensor', 'frozen'):
            def create(**kwargs):
                return PresentationCreepRisk(parameter_overrides=[
                    Parameter('zone_config',value=str(P.ROOT/'src/pp_bringup/config/zone_manager.yaml')),
                    Parameter('right_lanes',value=1),Parameter('left_lanes',value=0),
                    Parameter('occlusion_creep_speed',value=speed),
                    Parameter('occlusion_preview_distance',value=40.)], **kwargs)
            P.R.RiskEvaluator=create
            h=P.RiskHarness()
            try:
                for tick in (1,2,3): h.step(tick, route_s=0., speed=0.)
                h.step(4, route_s=30., speed=0.)
                if case=='blocked':
                    msg=P.R.obstacle_map();msg.obstacles[0].pose.position.y=0.
                    h.obstacle_pub.publish(msg);h.flush(.03)
                target=h.step(5, people=None if case=='missing' else
                    [P.R.person(x=54.,y=0.)] if case=='child' else (), route_s=51.,
                    speed=speed+.01 if case=='above' else speed, camera=case!='sensor')
                if case in ('cap','frozen'):
                    assert target.speed==speed and not target.emergency, (speed,case,target)
                else:
                    assert target.speed==0. and target.emergency, (speed,case,target)
                if case=='missing':assert not any(r.tick==5 for r in h.requests)
                if case=='frozen':assert not h.risk.set_parameters([Parameter('occlusion_creep_speed',value=.5)])[0].successful
                cases.append(dict(speed=speed,case=case,status='passed',target_speed=target.speed))
                print('CREEP_GRID_ROS',speed,case,'passed',flush=True)
            finally:h.close()
    return dict(status='passed',cases=cases,launch_cases=launch,synthetic_inputs=True,
                actual_ROS_nodes=True,CARLA_closed_loop_run=False,selected_operational_speed=None)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    result=run();a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(result,indent=2)+'\n')
