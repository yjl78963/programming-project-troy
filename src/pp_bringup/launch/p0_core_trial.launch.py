"""Explicit P0 judgment-node launch. Inputs must come from a separate pipeline."""
from pathlib import Path
import math
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def core_plan(repository, python_executable, lane_width=3.5, left_lanes=1):
    root=Path(repository).resolve()
    python=Path(python_executable).expanduser().absolute()
    if not python.is_file() or not os.access(python,os.X_OK):
        raise ValueError('TRIAL_PYTHON_NOT_EXECUTABLE')
    if not math.isfinite(lane_width) or not 2.<=lane_width<=5. or type(left_lanes) is not int or left_lanes<0:
        raise ValueError('INVALID_ROAD_CONTEXT')
    config=root/'src/pp_bringup/config'
    names=('supervisor.yaml','risk_evaluator.yaml','zone_manager.yaml')
    if any(not (config/n).is_file() for n in names):
        raise ValueError('TRIAL_CONFIG_MISSING')
    sim={'use_sim_time':True}
    specs=[
        ('supervisor','pp_planning.supervisor_startup_trial',
         [str(config/'supervisor.yaml'),sim,{'method':'proposed'}]),
        ('risk_evaluator','pp_planning.risk_context_trial',
         [str(config/'risk_evaluator.yaml'),sim,
          {'zone_config':str(config/'zone_manager.yaml'),'lane_width':lane_width,'left_lanes':left_lanes}]),
        ('health_monitor','pp_safety.health_node',[sim]),
        ('zone_manager','pp_planning.zone_info_node',[str(config/'zone_manager.yaml'),sim]),
    ]
    return [dict(name=name,module=module,executable=str(python),parameters=parameters) for name,module,parameters in specs]


def _pipeline(context):
    value=lambda name:LaunchConfiguration(name).perform(context)
    plan=core_plan(value('repository'),value('python_executable'),float(value('lane_width')),int(value('left_lanes')))
    return [Node(executable=p['executable'],arguments=['-m',p['module']],name=p['name'],
                 parameters=p['parameters'],output='screen') for p in plan]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('repository',default_value=os.getcwd()),
        DeclareLaunchArgument('python_executable',default_value=os.path.expanduser('~/pp_venvs/detector_cpu/bin/python')),
        DeclareLaunchArgument('lane_width',default_value='3.5'),
        DeclareLaunchArgument('left_lanes',default_value='1'),
        OpaqueFunction(function=_pipeline),
    ])
