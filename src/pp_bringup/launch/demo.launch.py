"""presentation_trial.launch.py + traffic-rule stops (scenarios 5, 6; Kim Jaewon 12/14).

Same arguments as presentation_trial.launch.py (which in turn checks the integ.launch.py hash).
The only change: the risk evaluator runs inside pp_integration.rule_risk, which lowers its
speed request at crosswalk / school-bus stops. The hash-pinned files are not modified.

    ros2 launch pp_bringup demo.launch.py mode:=carla p0_trial:=true \
        scenario:=$PWD/scenarios/s5_crosswalk_stop.yaml controller:=own ...
    ... rule_stops:=false     # exactly presentation_trial (baseline for comparison)
    ... school_bus:=false     # crosswalk stops only
"""
import importlib.util
import sys
import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

RULE_MODEL = '~/pp_models/rule_v1.pt'
RISK_MODULES = ('pp_planning.presentation_creep_risk', 'pp_planning.presentation_risk',
                'pp_integration.risk_ctx', 'pp_integration.risk_ctx_p0')


def _load_trial():
    path = Path(__file__).resolve().with_name('presentation_trial.launch.py')
    spec = importlib.util.spec_from_file_location('presentation_trial_for_demo', path)
    trial = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(trial)
    original_node = trial.Node

    def rule_node(*args, **kwargs):
        arguments = list(kwargs.get('arguments', []))
        if kwargs.get('name') == 'risk_evaluator' and arguments[:1] == ['-m'] \
                and len(arguments) > 1 and arguments[1] in RISK_MODULES:
            kwargs['arguments'] = ['-m', 'pp_integration.rule_risk', '--base', arguments[1],
                                   *arguments[2:]]
            kwargs['parameters'] = [*kwargs.get('parameters', []), {
                'rule_scenario': LaunchConfiguration('scenario'),
                # launch_ros parses substituted strings as YAML: 'true' -> bool, '1.5' -> float
                'school_bus': LaunchConfiguration('school_bus'),
                'rule_decel': LaunchConfiguration('rule_decel'),
            }]
        return original_node(*args, **kwargs)
    return trial, rule_node


def generate_launch_description():
    trial, rule_node = _load_trial()
    description = trial.generate_launch_description()
    # presentation_trial's selected_node() looks Node up in its module globals at call time,
    # so swapping trial.Node before the pipeline runs is enough
    return LaunchDescription([
        DeclareLaunchArgument('rule_stops', default_value='true',
                              description='false = run presentation_trial unchanged'),
        DeclareLaunchArgument('school_bus', default_value='true'),
        DeclareLaunchArgument('rule_decel', default_value='1.5',
                              description='m/s^2, approach profile to the stop line'),
        # our CARLA-trained rule detector (scripts/collect_rule_dataset.py) once it exists,
        # otherwise stock COCO weights (bus only, no speed-limit-30 sign)
        DeclareLaunchArgument('rule_model', default_value=RULE_MODEL if os.path.isfile(
            os.path.expanduser(RULE_MODEL)) else '~/pp_models/yolo11n.pt'),
        DeclareLaunchArgument('rule_classes', default_value="['bus', 'speed_limit_30']" if os.path.isfile(
            os.path.expanduser(RULE_MODEL)) else "['bus']"),
        _Switch(trial, rule_node),
        # camera rule detector: our yolo_detector a second time, separate weights and topic
        # pp_integration.rule_detector: runs after fusion has finished the tick (not at the same
        # time as the C3 person detector, which kept the perception->judgment p95 over 50 ms);
        # full 1280 width and 10 px boxes so a 30 km/h sign is read ~30 m ahead, not ~11 m
        Node(executable=sys.executable, arguments=['-m', 'pp_integration.rule_detector'],
             name='rule_detector',
             output='screen', condition=IfCondition(LaunchConfiguration('rule_stops')),
             parameters=[{'use_sim_time': True, 'model': LaunchConfiguration('rule_model'),
                          'classes': LaunchConfiguration('rule_classes'),
                          'imgsz': 1280, 'conf': 0.4, 'half': True, 'min_box_height': 10.0,
                          'publish_debug_image': False, 'log_every': 200}],
             remappings=[('/perception/detections', '/perception/rule_detections'),
                         ('/perception/debug_image', '/perception/rule_debug_image')]),
        *description.entities,
    ])


class _Switch:
    """Launch entity that installs the rule-risk Node wrapper unless rule_stops:=false."""

    def __new__(cls, trial, rule_node):
        from launch.actions import OpaqueFunction

        def install(context):
            if LaunchConfiguration('rule_stops').perform(context) == 'true':
                trial.Node = rule_node
            return []
        return OpaqueFunction(function=install)
