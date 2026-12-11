#!/bin/bash
set -e

source /opt/ros/humble/setup.bash

# Build ros2_ws if not yet built or if src changed
if [ ! -f /ros2_ws/install/setup.bash ]; then
    cd /ros2_ws
    colcon build --symlink-install
fi
source /ros2_ws/install/setup.bash

# Start MicroXRCEAgent in background
MicroXRCEAgent udp4 -p 8888 &

# Start PX4 SITL + Gazebo gz_x500 headless (or with GUI if DISPLAY is set)
cd /opt/PX4-Autopilot
HEADLESS=${HEADLESS:-1} make px4_sitl gz_x500 &

# Start C++20 onboard autonomy HTTP/SSE server if built
if [ -x /onboard_cpp/build/uav_onboard ]; then
    /onboard_cpp/build/uav_onboard &
fi

# Keep container alive for ros2 run / exec
exec "$@"
