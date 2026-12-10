#!/usr/bin/env bash
set -e

if [ -f "/opt/ros/${ROS_DISTRO:-humble}/setup.bash" ]; then
  source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
fi

if [ -f /opt/serial_ws/install/setup.bash ]; then
  source /opt/serial_ws/install/setup.bash
fi

if [ -f /workspaces/ros2_ws/install/setup.bash ]; then
  source /workspaces/ros2_ws/install/setup.bash
fi

exec "$@"
