"""Manual-drive mode: lidar + base serial node + base_link->laser TF, without Nav2.

Lets the web panel drive the car by joystick (/cmd_vel -> serial_port_node -> base board) and
show the lidar in the odom frame. Mirrors the corresponding nodes of nav_car/launch/nav_launch.py.
The serial ports differ between cars, so the web server detects them and passes
lidar_port:=... base_port:=...
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os

# ~/agv_web/rplidar_py.py (one level above this launch/ directory)
_DRIVER = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'rplidar_py.py')


NAV_CAR_PARAMS = os.path.expanduser(
    '~/SLAM/nav_car/install/nav_car/share/nav_car/config/teb_local_nav2_params.yaml')


def ekf_node():
    """robot_localization EKF with nav_car's ekf_filter_node settings (fuses /odom + /imu).

    serial_port_node publishes /odom but not the odom->base_link TF (that code is commented
    out); in nav_car the EKF publishes it. Manual and mapping modes need it too (odom-frame
    lidar view, slam_toolbox)."""
    return Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
                output='log', parameters=[NAV_CAR_PARAMS, {'use_sim_time': False}])


def imu_tf():
    """base_link->imu_link, as in nav_car's nav_launch.py (the EKF needs it for /imu)."""
    return Node(package='tf2_ros', executable='static_transform_publisher',
                name='static_tf_base_imu', output='log',
                arguments=['-0.03', '0', '0', '0', '0', '0', 'base_link', 'imu_link'])


def lidar_loop(lidar_port):
    """RPLidar driver (our rplidar_py.py) in a restart loop.

    The vendor sllidar driver kept failing to start scanning on these cars while plain serial
    SCAN works, so the web panel uses its own small driver (same /scan output and angle
    convention). It resets/resyncs/restarts the scan itself; this bash loop additionally restarts
    it after *any* exit (also after the web server's watchdog SIGINTs it). Stopping the profile
    signals the whole process group, which ends the loop too (trap)."""
    return ExecuteProcess(
        name='rplidar_loop',
        cmd=['bash', '-c', [
            'trap "exit 0" INT TERM; while true; do '
            'python3 ' + _DRIVER + ' ', lidar_port, ' laser; '
            'echo "rplidar_py exited ($?), restarting in 3 s"; sleep 3; done']],
        output='screen',
    )


def generate_launch_description():
    lidar_port = LaunchConfiguration('lidar_port')
    base_port = LaunchConfiguration('base_port')
    return LaunchDescription([
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('base_port', default_value='/dev/ttyUSB1'),
        lidar_loop(lidar_port),
        ekf_node(),
        imu_tf(),
        Node(
            package='serial_port',
            executable='serial_port_node',
            name='serial_port_node',
            parameters=[{'_serial_port_name': base_port}],
            output='log',  # it prints odometry 20x per second; keep that out of the web log
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_tf_base_laser',
            arguments=['-0.03', '0', '0', '0', '0', '0', 'base_link', 'laser'],
            output='log',
        ),
    ])
