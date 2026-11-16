# AGV web control panel - ROS 2 Humble runtime image (arm64 / Raspberry Pi 4).
# Everything comes from apt: Nav2 (Smac Hybrid-A* + Regulated Pure Pursuit), slam_toolbox,
# robot_localization. The panel's own code (server, launch files, drivers) is bind-mounted from
# the host, so code changes only need a container restart, not a rebuild.
FROM ros:humble-ros-base

ARG DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-navigation2 \
        ros-humble-slam-toolbox \
        ros-humble-robot-localization \
        ros-humble-rmw-cyclonedds-cpp \
        python3-flask \
        python3-serial \
        python3-yaml \
        python3-numpy \
    && rm -rf /var/lib/apt/lists/*

# Same uid/gid as the host user so files written to the bind-mounted project (maps, state)
# keep their owner; dialout gives access to /dev/ttyUSB*.
RUN groupadd -g 1000 ubuntu && useradd -m -u 1000 -g 1000 -G dialout -s /bin/bash ubuntu

ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    PYTHONUNBUFFERED=1 \
    RCUTILS_COLORIZED_OUTPUT=0

USER ubuntu
WORKDIR /home/ubuntu/agv_web
CMD ["./run.sh"]
