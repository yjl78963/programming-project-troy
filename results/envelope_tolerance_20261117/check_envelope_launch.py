import importlib.util
import itertools
import json
from pathlib import Path
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.utilities import perform_substitutions

root=Path.cwd()
checks=[]
for preview,creep,tolerance in itertools.product(('false','true'),repeat=3):
    spec=importlib.util.spec_from_file_location('trial',root/'src/pp_bringup/launch/presentation_trial.launch.py')
    trial=importlib.util.module_from_spec(spec);spec.loader.exec_module(trial)
    nodes=[]
    def capture(*a,**kw):
        nodes.append(kw)
        return ExecuteProcess(cmd=['true'])
    trial.Node=capture
    control=trial.load_control('/tmp/troy-integ.launch.py')
    control.get_package_share_directory=lambda _:str(root/'src/pp_bringup')
    context=LaunchContext()
    for entity in control.generate_launch_description().entities:
        if isinstance(entity,DeclareLaunchArgument):
            context.launch_configurations[entity.name]=perform_substitutions(context,entity.default_value)
    context.launch_configurations.update(p0_trial='true',occlusion_preview=preview,occlusion_creep=creep,occlusion_envelope_tolerance=tolerance,
        mode='bag',bag='/tmp/troy-s3-inputs/extracted/closed_s3_prop_replay_det',dds_profile='none')
    control._pipeline(context)
    risks=[n for n in nodes if n.get('name')=='risk_evaluator']
    assert len(risks)==1
    node=risks[0]
    args=node.get('arguments',[])
    params={k:v for p in node.get('parameters',[]) if isinstance(p,dict) for k,v in p.items()}
    if preview=='true' or creep=='true' or tolerance=='true':
        assert args[:2]==['-m','pp_planning.presentation_creep_risk']
        assert params['occlusion_preview_distance']==(40. if preview=='true' else 0.)
        assert params['occlusion_creep_speed']==(1. if creep=='true' else 0.)
        assert params['occlusion_distance_tolerance']==(1. if tolerance=='true' else 0.)
    else:assert args[:2]==['-m','pp_planning.presentation_risk']
    checks.append(dict(preview=preview,creep=creep,tolerance=tolerance,passed=True))
context.launch_configurations['occlusion_envelope_tolerance']='invalid'
try:control._pipeline(context)
except RuntimeError:checks.append(dict(invalid_flag_rejected=True))
else:raise AssertionError('invalid flag accepted')
Path('/tmp/troy-tolerance-results/launch.json').write_text(json.dumps(checks,indent=2)+'\n')
print('LAUNCH_CHECK_PASS',len(checks))
