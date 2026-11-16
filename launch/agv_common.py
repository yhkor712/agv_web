"""Shared launch pieces for the three web-panel modes (ROS 2 Humble).

Hardware nodes (same in every mode):
  * rplidar_py.py   - RPLidar A1 driver (our own), /scan in frame 'laser', in a restart loop
  * agv_base.py     - base-board driver: /cmd_vel -> board, board -> /odom + /imu
  * EKF             - robot_localization, fuses /odom (v) + /imu (yaw rate), publishes
                      odom->base_link and /odometry/filtered
  * static TFs      - base_link->laser, base_link->imu_link
"""
import os

from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PROJECT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG_DIR = os.path.join(PROJECT_DIR, 'config')
LIDAR_DRIVER = os.path.join(PROJECT_DIR, 'rplidar_py.py')
BASE_DRIVER = os.path.join(PROJECT_DIR, 'agv_base.py')

# Mounting positions relative to base_link (metres), from the old nav_car setup.
LASER_XYZ = ('-0.03', '0', '0')
IMU_XYZ = ('-0.03', '0', '0')


def port_args():
    return [
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('base_port', default_value='/dev/ttyUSB1'),
        # steer_angle | yaw_rate : meaning of the 2nd command float (see agv_base.py)
        DeclareLaunchArgument('base_mode', default_value='steer_angle'),
        # vehicle parameters (web panel settings, see config_store.py)
        DeclareLaunchArgument('steer_gain', default_value='0.52'),
        DeclareLaunchArgument('wheelbase', default_value='0.15'),
        DeclareLaunchArgument('max_steer', default_value='0.6'),
    ]


def lidar_loop():
    """RPLidar driver in a bash restart loop.

    The vendor sllidar driver kept failing to start scanning on this car while plain serial
    SCAN works, so the panel uses its own small driver. The loop restarts it after *any* exit
    (also after the web server's watchdog SIGINTs it). Stopping the profile signals the whole
    process group, which ends the loop too (trap)."""
    return ExecuteProcess(
        name='rplidar_loop',
        cmd=['bash', '-c', [
            'trap "exit 0" INT TERM; while true; do '
            'python3 ' + LIDAR_DRIVER + ' ', LaunchConfiguration('lidar_port'), ' laser; '
            'echo "rplidar_py exited ($?), restarting in 3 s"; sleep 3; done']],
        output='screen',
    )


def base_driver():
    return ExecuteProcess(
        name='agv_base',
        cmd=['python3', BASE_DRIVER, LaunchConfiguration('base_port'),
             '--mode', LaunchConfiguration('base_mode'),
             '--steer-gain', LaunchConfiguration('steer_gain'),
             '--wheelbase', LaunchConfiguration('wheelbase'),
             '--max-steer', LaunchConfiguration('max_steer')],
        output='screen',
        respawn=True,
        respawn_delay=3.0,
    )


def ekf_node():
    return Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
                output='log', parameters=[os.path.join(CONFIG_DIR, 'ekf.yaml')])


def _static_tf(name, xyz, child):
    return Node(package='tf2_ros', executable='static_transform_publisher', name=name,
                output='log',
                arguments=['--x', xyz[0], '--y', xyz[1], '--z', xyz[2],
                           '--frame-id', 'base_link', '--child-frame-id', child])


def static_tfs():
    return [_static_tf('static_tf_base_laser', LASER_XYZ, 'laser'),
            _static_tf('static_tf_base_imu', IMU_XYZ, 'imu_link')]


def hardware():
    """Everything a mode needs to drive the car and see the lidar in the odom frame."""
    return [lidar_loop(), base_driver(), ekf_node()] + static_tfs()
