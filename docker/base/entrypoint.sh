#!/usr/bin/env bash
# Entrypoint for every Tondo container: build the ROS environment, then hand
# over to the Compose command (exec keeps PID 1 so signals reach the node).
set -e

# shellcheck source=/dev/null
source /opt/ros/jazzy/setup.bash

if [ -f /ros2_ws/install/setup.bash ]; then
  # shellcheck source=/dev/null
  source /ros2_ws/install/setup.bash
fi

exec "$@"
