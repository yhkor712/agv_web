#!/usr/bin/env bash
# AGV web control panel launcher (ROS 2 Humble): source ROS, set the domain, start the server.
# Normally runs inside the Docker container (docker/compose.yaml); also works in any shell that
# has /opt/ros/humble.  Env: AGV_DOMAIN_ID=1, AGV_WEB_PORT=8080, AGV_BASE_MODE=steer_angle
cd "$(dirname "$(readlink -f "$0")")" || exit 1

# Keep in sync with ROS_SETUP_FILES in process_manager.py.
if [ -f /opt/ros/humble/setup.bash ]; then
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
else
    echo "run.sh: error: /opt/ros/humble/setup.bash not found (run inside the agv-humble container)" >&2
    exit 1
fi

export AGV_DOMAIN_ID="${AGV_DOMAIN_ID:-1}"
export ROS_DOMAIN_ID="$AGV_DOMAIN_ID"
export PYTHONUNBUFFERED=1
export RCUTILS_COLORIZED_OUTPUT=0

exec python3 server.py "$@"
