"""Mapping mode: lidar + base serial node + base_link->laser TF + slam_toolbox (online async).

Drive the car around with the web joystick; slam_toolbox publishes a growing /map and TF
map->odom (the base node publishes odom->base_link). Save it from the web panel (map_saver_cli).
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from manual_launch import lidar_loop, ekf_node, imu_tf  # noqa: E402  (shared helpers)

SLAM_DEFAULTS = '/opt/ros/galactic/share/slam_toolbox/config/mapper_params_online_async.yaml'


def generate_launch_description():
    lidar_port = LaunchConfiguration('lidar_port')
    base_port = LaunchConfiguration('base_port')
    return LaunchDescription([
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('base_port', default_value='/dev/ttyUSB1'),
        lidar_loop(lidar_port),
        ekf_node(),                     # odom->base_link TF (see manual_launch.ekf_node)
        imu_tf(),
        Node(package='serial_port', executable='serial_port_node', name='serial_port_node',
             parameters=[{'_serial_port_name': base_port}], output='log'),
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='static_tf_base_laser', output='log',
             arguments=['-0.03', '0', '0', '0', '0', '0', 'base_link', 'laser']),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
             output='screen',
             parameters=[SLAM_DEFAULTS, {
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
