"""Mapping mode: manual-drive hardware + slam_toolbox (online async).

Drive the car around with the web joystick; slam_toolbox publishes a growing /map and TF
map->odom (the EKF publishes odom->base_link). Save it from the web panel (map_saver_cli).
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import agv_common as common  # noqa: E402


def generate_launch_description():
    slam_defaults = os.path.join(get_package_share_directory('slam_toolbox'),
                                 'config', 'mapper_params_online_async.yaml')
    return LaunchDescription(common.port_args() + common.hardware() + [
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
             output='screen',
             parameters=[slam_defaults, {
                 'use_sim_time': False,
                 'mode': 'mapping',
                 'odom_frame': 'odom',
                 'map_frame': 'map',
                 'base_frame': 'base_link',     # this robot has no base_footprint
                 'scan_topic': '/scan',
                 'resolution': 0.05,
                 'max_laser_range': 12.0,       # RPLidar range
                 'map_update_interval': 2.0,    # web map refresh
                 'minimum_travel_distance': 0.2,  # small, slow robot (0.15 m/s max)
                 'minimum_travel_heading': 0.2,
                 'transform_publish_period': 0.05,
             }]),
    ])
