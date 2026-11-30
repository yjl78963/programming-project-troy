"""S2/S3/S5/S6 (parked occluder, hidden child crossing): bridge + stub supervisor.

    ros2 launch pp_bringup s2.launch.py                      # from the repo root
    ros2 launch pp_bringup s2.launch.py scenario:=scenarios/s2_parked_crossing.yaml stub_speed:=6.0
    ros2 launch pp_bringup s2.launch.py use_stub:=false      # when the real supervisor runs
    ros2 launch pp_bringup s2.launch.py detection:=true      # also run the YOLO detector
    ros2 launch pp_bringup s2.launch.py gt:=true             # GT visibility camera (evaluation runs)
    ros2 launch pp_bringup s2.launch.py controller:=own      # our controller instead of the LocalPlanner
    ros2 launch pp_bringup s2.launch.py scenario:=$PWD/scenarios/s6_bus.yaml   # S5 / S6: pass the yaml
    ros2 launch pp_bringup s2.launch.py exit_with_bridge:=false  # keep other nodes running after the bridge ends
By default the whole launch shuts down when the bridge exits (route finished / error), so runs can be
chained in one shell line or a script.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, Shutdown
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _repo_root():
    # with --symlink-install this file resolves into <repo>/src/pp_bringup/launch/
    here = os.path.dirname(os.path.realpath(__file__))
    root = os.path.abspath(os.path.join(here, '..', '..', '..'))
    return root if os.path.isdir(os.path.join(root, 'scenarios')) else os.getcwd()


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('pp_bringup'), 'config')
    default_scn = os.path.join(_repo_root(), 'scenarios', 's2_parked_crossing.yaml')
    bridge = Node(package='pp_bridge', executable='carla_bridge', name='carla_bridge', output='screen',
                  parameters=[os.path.join(cfg, 'sensors.yaml'), os.path.join(cfg, 'bridge.yaml'),
                              {'scenario_file': LaunchConfiguration('scenario'),
                               'realtime': LaunchConfiguration('realtime'),
                               'realtime_rate': LaunchConfiguration('realtime_rate'),
                               'start_delay': LaunchConfiguration('start_delay'),
                               'gt_visibility': LaunchConfiguration('gt'),
                               'controller': LaunchConfiguration('controller'),
                               'own.cap_guard_taper': LaunchConfiguration('cap_guard_taper'),
                               'carla_pythonapi': LaunchConfiguration('carla_pythonapi'),
                               'use_sim_time': False}])
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value=default_scn),
        DeclareLaunchArgument('stub_speed', default_value='8.33', description='m/s'),
        DeclareLaunchArgument('use_stub', default_value='true'),
        DeclareLaunchArgument('stub_profile', default_value='none',
                              description='"t:v,..." target steps for controller tests (stub_supervisor.py)'),
        DeclareLaunchArgument('realtime', default_value='false'),
        DeclareLaunchArgument('start_delay', default_value='2.0',
                              description='s before the first tick (other nodes subscribe / load)'),
        DeclareLaunchArgument('realtime_rate', default_value='1.0',
                              description='with realtime:=true: sim speed / wall clock (0.25 = 4x slower)'),
        DeclareLaunchArgument('detection', default_value='false'),
        DeclareLaunchArgument('gt', default_value='false'),
        DeclareLaunchArgument('cap_guard_taper', default_value='0.0',
                              description='Explicit controller taper selection: 0.0 baseline, 1.0 taper'),
        DeclareLaunchArgument('carla_pythonapi', default_value='~/carla/PythonAPI/carla'),
        DeclareLaunchArgument('controller', default_value='lp',
                              description='lp = CARLA LocalPlanner, own = Stanley + speed profile + PID'),
        DeclareLaunchArgument('exit_with_bridge', default_value='true',
                              description='shut down all nodes when the bridge exits'),
        bridge,
        RegisterEventHandler(
            OnProcessExit(target_action=bridge,
                          on_exit=[Shutdown(reason='carla_bridge exited')]),
            condition=IfCondition(LaunchConfiguration('exit_with_bridge'))),
        Node(package='pp_bridge', executable='stub_supervisor', name='stub_supervisor',
             output='screen', condition=IfCondition(LaunchConfiguration('use_stub')),
             parameters=[{'speed': LaunchConfiguration('stub_speed'),
                          'profile': LaunchConfiguration('stub_profile'), 'use_sim_time': True}]),
        Node(package='pp_detection', executable='yolo_detector', name='yolo_detector',
             output='screen', condition=IfCondition(LaunchConfiguration('detection')),
             parameters=[os.path.join(cfg, 'detection.yaml'), {'use_sim_time': True}]),
    ])
