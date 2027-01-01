#!/usr/bin/env bash
# Entrypoint for every Tondo container: source both the system and the baked
# Tondo workspace, then hand over to the Compose command. Fail clearly if an
# older image or an incomplete build did not provide the baked workspace.
set -e

# shellcheck source=/dev/null
source /opt/ros/jazzy/setup.bash

if [ ! -f /ros2_ws/install/setup.bash ]; then
  echo "Missing baked Tondo workspace: /ros2_ws/install/setup.bash" >&2
  exit 1
fi

# shellcheck source=/dev/null
source /ros2_ws/install/setup.bash

exec "$@"
