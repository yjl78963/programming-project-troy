"""Explicit AEB comparison launch: external perception and clock are required."""
import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def aeb_plan(repository, python_executable):
    root = Path(repository).resolve()
    python = Path(python_executable).expanduser().absolute()
    if not python.is_file() or not os.access(python, os.X_OK):
        raise ValueError('AEB_TRIAL_PYTHON_NOT_EXECUTABLE')
    config = root / 'src/pp_bringup/config'
    if any(not (config/name).is_file() for name in ('supervisor.yaml', 'aeb_baseline.yaml', 'aeb_straight_trial.yaml', 'zone_manager.yaml')):
        raise ValueError('AEB_TRIAL_CONFIG_MISSING')
    sim = {'use_sim_time': True}
    specs = [
        ('supervisor', 'pp_planning.supervisor_startup_trial',
         [str(config/'supervisor.yaml'), sim, {'method': 'aeb'}]),
        ('aeb_baseline', 'pp_safety.aeb_speed_trial',
         [str(config/'aeb_baseline.yaml'), sim, str(config/'aeb_straight_trial.yaml')]),
        ('health_monitor', 'pp_safety.health_node', [sim]),
        ('zone_manager', 'pp_planning.zone_info_node', [str(config/'zone_manager.yaml'), sim]),
    ]
    return [dict(name=n, module=m, executable=str(python), parameters=p) for n,m,p in specs]


def _pipeline(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    return [Node(executable=p['executable'], arguments=['-m', p['module']], name=p['name'],
                 parameters=p['parameters'], output='screen')
            for p in aeb_plan(value('repository'), value('python_executable'))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('repository', default_value=os.getcwd()),
        DeclareLaunchArgument('python_executable', default_value=os.path.expanduser('~/pp_venvs/detector_cpu/bin/python')),
        OpaqueFunction(function=_pipeline),
    ])
