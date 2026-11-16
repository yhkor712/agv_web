#!/usr/bin/env bash
# AGV web control panel launcher: source ROS 2 workspaces, set the domain, start the server.
# Usage: ./run.sh            (env: AGV_DOMAIN_ID=1, AGV_WEB_PORT=8080)
cd "$(dirname "$(readlink -f "$0")")" || exit 1

H="${HOME:-/home/ubuntu}"
for f in \
    /opt/ros/galactic/setup.bash \
    "$H/SLAM/rplidar_ros2/install/setup.bash" \
    "$H/SLAM/nav_car/install/setup.bash" \
    "$H/SLAM/my_test_py/install/setup.bash" \
    "$H/SLAM/teb_local_planner/install/setup.bash" \
    "$H/SLAM/serial_ws/install/setup.bash"; do
    if [ -f "$f" ]; then
        # shellcheck disable=SC1090
        source "$f"
    else
        echo "run.sh: warning: $f not found" >&2
    fi
done

export AGV_DOMAIN_ID="${AGV_DOMAIN_ID:-1}"
export ROS_DOMAIN_ID="$AGV_DOMAIN_ID"
export PYTHONUNBUFFERED=1
export RCUTILS_COLORIZED_OUTPUT=0

exec python3 server.py "$@"
