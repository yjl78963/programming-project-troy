"""YOLO detector alone, e.g. on rosbag playback:

    ros2 bag play ~/pp_bags/<bag> --loop          # (no --clock: the bag has /clock)
    ros2 launch pp_bringup detection.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('pp_bringup'), 'config', 'detection.yaml')
    return LaunchDescription([
        Node(package='pp_detection', executable='yolo_detector', name='yolo_detector',
             output='screen', parameters=[cfg, {'use_sim_time': True}]),
    ])
