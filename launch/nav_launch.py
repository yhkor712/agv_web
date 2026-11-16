"""Navigation mode (ROS 2 Humble): hardware + map_server/AMCL + Nav2.

Nav2 nodes are started directly (not via nav2_bringup) so the set of servers matches this car:
  localization : map_server, amcl                      (lifecycle_manager_localization)
  navigation   : controller_server (Regulated Pure Pursuit), planner_server (Smac Hybrid-A*),
                 behavior_server (backup/wait, no spin), bt_navigator, waypoint_follower
                                                       (lifecycle_manager_navigation)
The controller publishes /cmd_vel directly (no velocity_smoother; RPP limits acceleration).
params_file is the copy written by maps.nav_params_file() (selected map, absolute BT paths).
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import agv_common as common  # noqa: E402

LOCALIZATION = ['map_server', 'amcl']
NAVIGATION = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator',
              'waypoint_follower']
TF_REMAP = [('/tf', 'tf'), ('/tf_static', 'tf_static')]


def _nav_node(package, executable, name, params):
    return Node(package=package, executable=executable, name=name, output='screen',
                parameters=[params], remappings=TF_REMAP)


def _lifecycle_manager(name, nodes):
    return Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name=name,
                output='screen',
                parameters=[{'use_sim_time': False, 'autostart': True, 'node_names': nodes,
                             'bond_timeout': 10.0}])


def generate_launch_description():
    params = LaunchConfiguration('params_file')
    return LaunchDescription(common.port_args() + [
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(common.PROJECT_DIR, '.nav_params.yaml')),
    ] + common.hardware() + [
        _nav_node('nav2_map_server', 'map_server', 'map_server', params),
        _nav_node('nav2_amcl', 'amcl', 'amcl', params),
        _lifecycle_manager('lifecycle_manager_localization', LOCALIZATION),

        _nav_node('nav2_controller', 'controller_server', 'controller_server', params),
        _nav_node('nav2_planner', 'planner_server', 'planner_server', params),
        _nav_node('nav2_behaviors', 'behavior_server', 'behavior_server', params),
        _nav_node('nav2_bt_navigator', 'bt_navigator', 'bt_navigator', params),
        _nav_node('nav2_waypoint_follower', 'waypoint_follower', 'waypoint_follower', params),
        _lifecycle_manager('lifecycle_manager_navigation', NAVIGATION),
    ])
