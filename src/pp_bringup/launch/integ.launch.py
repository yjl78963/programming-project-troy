"""Full pipeline: detector + fusion/tracking + zone + risk + health + supervisor (+ AEB baseline).

Two modes:
  mode:=bag    replay a recorded bag (no CARLA). Open loop: the decisions do not move the ego.
               /control/* and /perception/* in the bag are not replayed (our nodes publish them).
  mode:=carla  closed loop with the CARLA bridge (s2.launch.py with the stub supervisor off).

Run from the repo root (scenario / config paths):
    ros2 launch pp_bringup integ.launch.py mode:=bag \
        bag:=$HOME/pp_bags/20261103_S2_samples/20261103_S2_d25m_vp2_seed1 half:=false
    ros2 launch pp_bringup integ.launch.py mode:=carla \
        scenario:=$PWD/scenarios/s2_parked_crossing.yaml controller:=own
    ... method:=aeb | fixed_slow     # Baseline A / B (README 7)
    ... lane_width:=4.0              # R1 / R2 (Town10 S2/S5/S6/S7: 3.5)
    ... feet_margin_px:=-1           # feet provider off (every box visible, 11/07 rehearsal)
    ... p0_trial:=true               # PR #3 opt-in P0 modules (Lee Yongjae, 11/08): startup
                                     # supervisor (3 ready ticks, 5 s timeout) + risk that maps
                                     # -0.05..0 m/s to 0 (our providers: risk_evaluator_ctx_p0).
    ... left_lanes:=0 right_lanes:=1 # S6 (ego in the inner lane)
    ... realtime:=true realtime_rate:=0.25   # mode:=carla: 5 ticks/s wall clock, so the startup
                                     # supervisor sees each tick's inputs before the next tick
In another terminal: ros2 run pp_integration integ_watch --ros-args -p use_sim_time:=true -p csv:=...

Needs pp_tracking, pp_planning, pp_safety (PR #3) and pp_integration in the workspace.
Context providers (flat ground, feet, road edge, no crosswalk rule): pp_integration/context.py.
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable,
                            Shutdown, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# replayed in mode:=bag; everything our nodes publish (/perception/*, /planning/*, /control/*,
# /system/*) is left out so the bag's stub commands do not mix with the supervisor's output
BAG_TOPICS = ['/clock', '/tf', '/tf_static',
              '/ego/state', '/ego/camera/front/image_raw', '/ego/camera/front/camera_info',
              '/ego/lidar/points', '/map/route', '/map/zones', '/map/static_obstacles',
              '/sim/events', '/sim/fault', '/sim/gt/actors']


def _pipeline(context):
    cfg = os.path.join(get_package_share_directory('pp_bringup'), 'config')
    c = lambda name: os.path.join(cfg, name)
    arg = lambda name: LaunchConfiguration(name).perform(context)
    mode, method = arg('mode'), arg('method')
    if mode not in ('bag', 'carla'):
        raise RuntimeError('mode must be bag or carla')
    if method not in ('proposed', 'aeb', 'fixed_slow'):
        raise RuntimeError('method must be proposed, aeb or fixed_slow')
    sim = {'use_sim_time': True}
    p0 = arg('p0_trial') == 'true'
    actions = []
    # Fast DDS profile with an 8 MB shared-memory segment (PR #3 scripts/fastdds_local.xml).
    # Without it best-effort subscribers (health, fusion) lose most 2.7 MB camera frames
    # (11/07 rehearsal: camera MISSING_TICKS -> SENSOR_FAULT). Loopback only: dds_profile:=none
    # when two PCs are connected (ROS_DOMAIN_ID=42).
    profile = arg('dds_profile')
    if profile == 'auto':
        profile = os.path.join(_root(), 'scripts', 'fastdds_local.xml')
    if profile != 'none':
        if not os.path.isfile(profile):
            raise RuntimeError(f'dds_profile not found: {profile} (dds_profile:=none to skip)')
        actions += [SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', profile),
                    SetEnvironmentVariable('FASTDDS_DEFAULT_PROFILES_FILE', profile)]

    if mode == 'carla':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('pp_bringup'), 'launch', 's2.launch.py')),
            launch_arguments={'scenario': arg('scenario'), 'use_stub': 'false',
                              'detection': 'false', 'gt': arg('gt'),
                              'controller': arg('controller'), 'realtime': arg('realtime'),
                              'realtime_rate': arg('realtime_rate'),
                              'start_delay': arg('start_delay'),
                              'exit_with_bridge': arg('exit_with_bridge')}.items()))
    else:
        bag = os.path.expanduser(arg('bag'))
        if not os.path.isdir(bag):
            raise RuntimeError(f'bag folder not found: {bag}')
        # no --clock: the bag already has the bridge's /clock (sim time)
        play = ExecuteProcess(
            cmd=['ros2', 'bag', 'play', bag, '--rate', arg('rate'), '--topics'] + BAG_TOPICS,
            output='screen', name='bag_play')
        actions.append(TimerAction(period=float(arg('bag_delay')), actions=[play]))
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=play,
            on_exit=[TimerAction(period=3.0, actions=[Shutdown(reason='bag finished')])])))

    actions += [
        Node(package='pp_detection', executable='yolo_detector', name='yolo_detector',
             output='screen',
             parameters=[c('detection.yaml'), sim,
                         {'half': arg('half') == 'true', 'publish_debug_image': arg('debug_image') == 'true'},
                         {'conf': float(arg('conf'))} if arg('conf') else {}]),
        Node(package='pp_integration', executable='fusion_tracker_ctx', name='fusion_tracker',
             output='screen', parameters=[c('fusion_tracker.yaml'), sim,
                                          {'feet_margin_px': float(arg('feet_margin_px'))}]),
        Node(package='pp_safety', executable='health_monitor', name='health_monitor',
             output='screen', parameters=[sim]),
        Node(package='pp_planning', executable='zone_manager', name='zone_manager',
             output='screen', parameters=[c('zone_manager.yaml'), sim]),
        _planning_node('supervisor', 'supervisor', 'supervisor_startup_trial', p0,
                       parameters=[c('supervisor.yaml'), sim, {'method': method}]),
    ]
    if method == 'proposed':
        risk_params = [c('risk_evaluator.yaml'), sim,
                       {'lane_width': float(arg('lane_width')), 'left_lanes': int(arg('left_lanes')),
                        'right_lanes': int(arg('right_lanes')), 'zone_config': c('zone_manager.yaml')}]
        # p0: our current providers + PR #3 speed tolerance (pp_integration/risk_ctx_p0.py; PR #3
        # risk_context_trial is the same composition with a pinned 790f8fe copy of the providers)
        actions.append(Node(package='pp_integration',
                            executable='risk_evaluator_ctx_p0' if p0 else 'risk_evaluator_ctx',
                            name='risk_evaluator', output='screen', parameters=risk_params))
    elif method == 'aeb':
        actions.append(Node(package='pp_safety', executable='aeb_baseline', name='aeb_baseline',
                            output='screen', parameters=[c('aeb_baseline.yaml'), sim]))
    if arg('rviz') == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2',
                            arguments=['-d', os.path.join(get_package_share_directory('pp_bringup'),
                                                          'rviz', 'pp.rviz')],
                            parameters=[sim]))
    return actions


def _planning_node(name, executable, trial_module, trial, parameters):
    # PR #3 trial modules have no console script: run them as `python3 -m pp_planning.<module>`
    # (needs `colcon build --symlink-install` so pp_planning._integration_reference is importable)
    if trial:
        return Node(executable=sys.executable, arguments=['-m', f'pp_planning.{trial_module}'],
                    name=name, output='screen', parameters=parameters)
    return Node(package='pp_planning', executable=executable, name=name, output='screen',
                parameters=parameters)


def _root():
    # with --symlink-install this file resolves into <repo>/src/pp_bringup/launch/
    here = os.path.dirname(os.path.realpath(__file__))
    root = os.path.abspath(os.path.join(here, '..', '..', '..'))
    return root if os.path.isdir(os.path.join(root, 'scenarios')) else os.getcwd()


def generate_launch_description():
    root = _root()
    D = DeclareLaunchArgument
    return LaunchDescription([
        D('mode', default_value='bag', description='bag | carla'),
        D('method', default_value='proposed', description='proposed | aeb | fixed_slow'),
        D('bag', default_value='', description='mode:=bag: bag folder'),
        D('rate', default_value='1.0', description='mode:=bag: replay rate'),
        D('bag_delay', default_value='8.0', description='mode:=bag: s to wait for nodes (YOLO load)'),
        D('scenario', default_value=os.path.join(root, 'scenarios', 's2_parked_crossing.yaml')),
        D('controller', default_value='own'),
        D('gt', default_value='false'),
        D('realtime', default_value='false'),
        D('realtime_rate', default_value='1.0',
          description='mode:=carla with realtime:=true: sim speed / wall clock (write 0.25, not 1/4)'),
        D('start_delay', default_value='10.0',
          description='mode:=carla: s before the first bridge tick, so YOLO/fusion are loaded '
                      '(the P0 startup supervisor times out 5 s after the first tick)'),
        D('p0_trial', default_value='false',
          description='true = PR #3 opt-in startup supervisor + speed-tolerant risk (11/08)'),
        D('exit_with_bridge', default_value='true'),
        D('half', default_value='true', description='false on the GTX 1060 (slow FP16)'),
        D('debug_image', default_value='false'),
        D('conf', default_value='', description='detector confidence; empty = detection.yaml (c3 0.6)'),
        D('lane_width', default_value='3.5', description='R1/R2 4.0, Town10 3.5'),
        D('left_lanes', default_value='1'),
        D('right_lanes', default_value='0',
          description='lanes right of the ego lane (S6 inner lane: 1, with left_lanes:=0)'),
        D('feet_margin_px', default_value='2.0',
          description='box bottom within this many px of the image bottom = feet not visible; '
                      '-1 = every box visible (11/07 rehearsal)'),
        D('rviz', default_value='false'),
        D('dds_profile', default_value='auto',
          description='auto = <repo>/scripts/fastdds_local.xml (8 MB SHM, loopback), none, or a path'),
        OpaqueFunction(function=_pipeline),
    ])
