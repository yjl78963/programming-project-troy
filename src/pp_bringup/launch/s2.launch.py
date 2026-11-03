"""S2 (parked vehicle, hidden child crossing): bridge + stub supervisor.

    ros2 launch pp_bringup s2.launch.py                      # from the repo root
    ros2 launch pp_bringup s2.launch.py scenario:=scenarios/s2_parked_crossing.yaml stub_speed:=6.0
    ros2 launch pp_bringup s2.launch.py use_stub:=false      # when the real supervisor runs
    ros2 launch pp_bringup s2.launch.py detection:=true      # also run the YOLO detector
    ros2 launch pp_bringup s2.launch.py gt:=true             # GT visibility camera (evaluation runs)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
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
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value=default_scn),
        DeclareLaunchArgument('stub_speed', default_value='8.33', description='m/s'),
        DeclareLaunchArgument('use_stub', default_value='true'),
        DeclareLaunchArgument('realtime', default_value='false'),
        DeclareLaunchArgument('detection', default_value='false'),
        DeclareLaunchArgument('gt', default_value='false'),
        Node(package='pp_bridge', executable='carla_bridge', name='carla_bridge', output='screen',
             parameters=[os.path.join(cfg, 'sensors.yaml'), os.path.join(cfg, 'bridge.yaml'),
                         {'scenario_file': LaunchConfiguration('scenario'),
                          'realtime': LaunchConfiguration('realtime'),
                          'gt_visibility': LaunchConfiguration('gt'),
                          'use_sim_time': False}]),
        Node(package='pp_bridge', executable='stub_supervisor', name='stub_supervisor',
             output='screen', condition=IfCondition(LaunchConfiguration('use_stub')),
             parameters=[{'speed': LaunchConfiguration('stub_speed'), 'use_sim_time': True}]),
        Node(package='pp_detection', executable='yolo_detector', name='yolo_detector',
             output='screen', condition=IfCondition(LaunchConfiguration('detection')),
             parameters=[os.path.join(cfg, 'detection.yaml'), {'use_sim_time': True}]),
    ])
