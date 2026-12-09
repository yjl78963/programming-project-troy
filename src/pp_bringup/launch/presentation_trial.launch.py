"""Delegate the known team launch with explicitly selected trial adapters."""
import hashlib
import importlib.util
import math
from pathlib import Path
import sys

from launch.substitutions import LaunchConfiguration
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node

CONTROL_LAUNCH_SHA256 = '9487a1e5068825ff802f4eb247d9758eb5dfb2107b0a03c49b19e2c2a8b6b3a8'
MODULES = {
    ('pp_safety','aeb_baseline'): 'pp_safety.aeb_speed_trial',
    ('pp_integration','risk_evaluator_ctx_p0'): 'pp_planning.presentation_risk',
    ('pp_integration','risk_evaluator_ctx'): 'pp_planning.presentation_risk',
    ('pp_integration','fusion_tracker_ctx'): 'pp_tracking.presentation_fusion',
}


def selected_node(*args, **kwargs):
    identity = (kwargs.get('package'), kwargs.get('executable'))
    module = MODULES.get(identity)
    if module:
        kwargs.pop('package')
        kwargs['executable'] = sys.executable
        kwargs['arguments'] = ['-m', module, *kwargs.get('arguments', [])]
        if identity == ('pp_safety', 'aeb_baseline'):
            profile = Path(__file__).resolve().parents[1]/'config/aeb_straight_trial.yaml'
            if not profile.is_file():
                raise RuntimeError('AEB_STRAIGHT_PROFILE_MISSING')
            kwargs['parameters'] = [*kwargs.get('parameters', []), str(profile)]
    return Node(*args, **kwargs)


def load_control(path):
    path = Path(path)
    if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != CONTROL_LAUNCH_SHA256:
        raise RuntimeError('CONTROL_LAUNCH_CHANGED: compare the current integ.launch.py before selecting adapters')
    spec = importlib.util.spec_from_file_location('presentation_control_launch', path)
    control = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(control)
    control.Node = selected_node
    original = control._pipeline
    def pipeline(context):
        if LaunchConfiguration('p0_trial').perform(context) != 'true':
            raise RuntimeError('presentation_trial requires p0_trial:=true')
        flag = LaunchConfiguration('response_grace').perform(context)
        if flag not in ('true', 'false'):
            raise RuntimeError('response_grace must be true or false')
        recovery_ticks = int(LaunchConfiguration('response_grace_recovery_ticks').perform(context))
        if not 1 <= recovery_ticks <= 5 or (flag != 'true' and recovery_ticks != 1):
            raise RuntimeError('response_grace_recovery_ticks must be 1..5 and requires response_grace:=true')
        creep = LaunchConfiguration('occlusion_creep').perform(context)
        source = LaunchConfiguration('occluder_source').perform(context)
        creep_speed = float(LaunchConfiguration('occlusion_creep_speed').perform(context))
        if not math.isfinite(creep_speed) or not 0 <= creep_speed <= 3.:
            raise RuntimeError('occlusion_creep_speed must be finite and 0..3 m/s')
        preview = LaunchConfiguration('occlusion_preview').perform(context)
        tolerance = LaunchConfiguration('occlusion_envelope_tolerance').perform(context)
        if tolerance not in ('true', 'false'):
            raise RuntimeError('occlusion_envelope_tolerance must be true/false')
        if preview not in ('true', 'false'):
            raise RuntimeError('occlusion_preview must be true/false')
        aeb_model=LaunchConfiguration('aeb_path_model').perform(context)
        positive=LaunchConfiguration('positive_clearance').perform(context)
        if aeb_model not in ('straight','swept') or positive not in ('true','false'):raise ValueError('INVALID_FOLLOWUP_PROFILE')
        recovery = LaunchConfiguration('integration_recovery').perform(context)
        if recovery not in ('true','false') or (recovery=='true' and flag!='true'):
            raise RuntimeError('integration_recovery must be true/false and requires response_grace:=true')
        if creep not in ('true', 'false') or source not in ('map', 'lidar'):
            raise RuntimeError('occlusion_creep must be true/false; occluder_source must be map/lidar')
        def trial_node(*args, **kwargs):
            if flag == 'true' and kwargs.get('name') == 'supervisor':
                arguments = list(kwargs.get('arguments', []))
                if arguments[:2] != ['-m', 'pp_planning.supervisor_startup_trial']:
                    raise RuntimeError('RESPONSE_GRACE_SUPERVISOR_ENTRYPOINT_CHANGED')
                arguments[1] = 'pp_planning.supervisor_response_grace'
                kwargs['arguments'] = arguments
                kwargs['parameters'] = [*kwargs.get('parameters', []),
                    {'response_grace_recovery_ticks': recovery_ticks}]
                if recovery=='true':
                    kwargs['parameters']=[*kwargs.get('parameters',[]),{'response_grace_negative_tolerance':.2}]
            identity = kwargs.get('package'), kwargs.get('executable')
            if recovery=='true' and identity==('pp_safety','aeb_baseline'):
                kwargs.pop('package');kwargs['executable']=sys.executable
                kwargs['arguments']=['-m','pp_safety.swept_aeb_trial' if aeb_model=='swept' else 'pp_safety.partial_aeb_trial',*kwargs.get('arguments',[])]
                profile=Path(__file__).resolve().parents[1]/'config/aeb_straight_trial.yaml'
                kwargs['parameters']=[*kwargs.get('parameters',[]),str(profile),
                    {'ego_speed_negative_tolerance':.2,'max_tilt':.05}]
            if recovery=='true' and identity==('pp_integration','fusion_tracker_ctx'):
                kwargs.pop('package');kwargs['executable']=sys.executable
                kwargs['arguments']=['-m','pp_tracking.partial_fusion',*kwargs.get('arguments',[])]
            if recovery=='true' and identity in (('pp_integration','risk_evaluator_ctx_p0'),('pp_integration','risk_evaluator_ctx')):
                kwargs['parameters']=[*kwargs.get('parameters',[]),{'ego_speed_negative_tolerance':.2}]
            if (creep == 'true' or preview == 'true' or tolerance == 'true') and identity in (('pp_integration','risk_evaluator_ctx_p0'), ('pp_integration','risk_evaluator_ctx')):
                kwargs.pop('package'); kwargs['executable'] = sys.executable
                kwargs['arguments'] = ['-m', 'pp_planning.presentation_creep_risk', *kwargs.get('arguments', [])]
                kwargs['parameters'] = [*kwargs.get('parameters', []), {'ego_lateral_offset':float(LaunchConfiguration('ego_lateral_offset').perform(context)),'occlusion_creep_speed': creep_speed if creep == 'true' else 0.,
                    'occlusion_preview_distance': 40. if preview == 'true' else 0.,
                    'occlusion_preview_deceleration': 1.5, 'occlusion_preview_step': .5,
                    'occlusion_distance_tolerance': 1. if tolerance == 'true' else 0.}]
            if source=='map' and identity==('pp_planning','zone_manager'):
                kwargs['parameters']=[*kwargs.get('parameters',[]),{'ego_lateral_offset':float(LaunchConfiguration('ego_lateral_offset').perform(context))}]
            if source == 'lidar' and identity == ('pp_planning','zone_manager'):
                kwargs.pop('package'); kwargs['executable'] = sys.executable
                kwargs['arguments'] = ['-m', 'pp_planning.lidar_zone_trial', *kwargs.get('arguments', [])]
                kwargs['parameters'] = [*kwargs.get('parameters', []), {'ego_lateral_offset':float(LaunchConfiguration('ego_lateral_offset').perform(context)),'occluder_source': 'lidar','positive_clearance':positive=='true',
                    'lidar_sparse_recovery': recovery=='true',
                    'lane_width': float(LaunchConfiguration('lane_width').perform(context)),
                    'left_lanes': int(LaunchConfiguration('left_lanes').perform(context)),
                    'right_lanes': int(LaunchConfiguration('right_lanes').perform(context))}]
            return selected_node(*args, **kwargs)
        control.Node = trial_node
        return original(context)
    control._pipeline = pipeline
    original_description = control.generate_launch_description
    def description():
        return LaunchDescription([
            DeclareLaunchArgument('ego_lateral_offset',default_value='0.0'),
            DeclareLaunchArgument('aeb_path_model',default_value='straight'),
            DeclareLaunchArgument('positive_clearance',default_value='false'),
            DeclareLaunchArgument('cap_guard_taper', default_value='0.0',
                description='Forwarded to CARLA bridge: 0.0 baseline, 1.0 throttle taper'),
            DeclareLaunchArgument('carla_pythonapi', default_value='~/carla/PythonAPI/carla'),
            DeclareLaunchArgument('response_grace', default_value='false',
                description='Explicit trial: bounded risk/AEB response-loss stop before persistent latch'),
            DeclareLaunchArgument('response_grace_recovery_ticks', default_value='1',
                description='Opt-in consecutive healthy frames before missing-budget reset: 1..5'),
            DeclareLaunchArgument('occlusion_creep', default_value='false', description='Opt-in side-occlusion creep (default 1 m/s)'),
            DeclareLaunchArgument('occlusion_creep_speed', default_value='1.0',
                description='Experimental side-occlusion cap 0..3 m/s; requires occlusion_creep:=true'),
            DeclareLaunchArgument('occlusion_preview', default_value='false',
                description='Opt-in spatial cap preview: 40 m, 0.5 m steps, 1.5 m/s^2'),
            DeclareLaunchArgument('occlusion_envelope_tolerance', default_value='false',
                description='Opt-in side-occlusion emergency tolerance: 1 m, target cap unchanged'),
            DeclareLaunchArgument('occluder_source', default_value='map', description='map baseline | lidar stationary sensor clusters'),
            DeclareLaunchArgument('integration_recovery', default_value='false',
                description='Opt-in Nov 10 retest: rebound tolerance .2, AEB tilt .05, partial position output'),
            *original_description().entities])
    control.generate_launch_description = description
    return control


def generate_launch_description():
    return load_control(Path(__file__).with_name('integ.launch.py')).generate_launch_description()
