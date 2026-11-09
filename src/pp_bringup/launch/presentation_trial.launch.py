"""Delegate the team's known launch while selecting three explicit trial adapters."""
import hashlib
import importlib.util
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
        def trial_node(*args, **kwargs):
            if flag == 'true' and kwargs.get('name') == 'supervisor':
                arguments = list(kwargs.get('arguments', []))
                if arguments[:2] != ['-m', 'pp_planning.supervisor_startup_trial']:
                    raise RuntimeError('RESPONSE_GRACE_SUPERVISOR_ENTRYPOINT_CHANGED')
                arguments[1] = 'pp_planning.supervisor_response_grace'
                kwargs['arguments'] = arguments
            return selected_node(*args, **kwargs)
        control.Node = trial_node
        return original(context)
    control._pipeline = pipeline
    original_description = control.generate_launch_description
    def description():
        return LaunchDescription([
            DeclareLaunchArgument('response_grace', default_value='false',
                description='Explicit trial: bounded risk/AEB response-loss stop before persistent latch'),
            *original_description().entities])
    control.generate_launch_description = description
    return control


def generate_launch_description():
    return load_control(Path(__file__).with_name('integ.launch.py')).generate_launch_description()
