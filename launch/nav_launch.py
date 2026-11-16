"""Navigation mode for the web panel.

Same as nav_car/launch/nav_launch.py (AMCL + map_server + Nav2 with nav_car's
teb_local_nav2_params.yaml, static TFs, base serial node, lidar), except that the lidar and base
serial ports are launch arguments: they differ between cars, and the web server detects them.
nav_car's own launch file is not modified.
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from manual_launch import lidar_loop  # noqa: E402  (shared RPLidar restart loop)


def generate_launch_description():
    bringup_dir = get_package_share_directory('nav_car')
    launch_dir = os.path.join(bringup_dir, 'launch')

    lidar_port = LaunchConfiguration('lidar_port')
    base_port = LaunchConfiguration('base_port')
    # The web server passes a copy of nav_car's params with map_server.yaml_filename set to the
    # map selected in the panel (maps.nav_params_file()).
    params_file = LaunchConfiguration('params_file')

    common = {'namespace': '', 'use_sim_time': 'false', 'autostart': 'true',
              'params_file': params_file, 'use_lifecycle_mgr': 'false'}

    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('base_port', default_value='/dev/ttyUSB1'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(
            bringup_dir, 'config', 'teb_local_nav2_params.yaml')),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'localization_launch.py')),
            launch_arguments=common.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'navigation_launch.py')),
            launch_arguments=dict(common, map_subscribe_transient_local='true').items()),

        Node(package='tf2_ros', executable='static_transform_publisher',
             name='static_transform_publisher', output='screen',
             arguments=['-0.03', '0', '0', '0', '0', '0', 'base_link', 'laser']),
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='static_transform_publisher', output='screen',
             arguments=['-0.03', '0', '0', '0', '0', '0', 'base_link', 'imu_link']),
        Node(package='serial_port', executable='serial_port_node', name='serial_port_node',
             parameters=[{'_serial_port_name': base_port}], output='log'),
        lidar_loop(lidar_port),
    ])
