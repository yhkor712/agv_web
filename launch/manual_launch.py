"""Manual-drive mode: lidar + base driver + EKF + static TFs, without Nav2.

The web joystick publishes /cmd_vel -> agv_base.py -> base board; the lidar is shown in the odom
frame. The serial ports are detected by the web server and passed as lidar_port:=... base_port:=...
"""
import os
import sys

from launch import LaunchDescription

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import agv_common as common  # noqa: E402


def generate_launch_description():
    return LaunchDescription(common.port_args() + common.hardware())
