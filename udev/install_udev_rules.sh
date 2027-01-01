#!/usr/bin/env bash
# Run on the robot host with sudo. Do not run this script in the ROS container.
set -euo pipefail
RULES_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
sudo install -m 0644 "$RULES_DIR/tondo.rules" /etc/udev/rules.d/tondo.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=tty --subsystem-match=input --action=add
printf 'Tondo udev rules installed. Expected links:\n'
printf '  /dev/tondo_lidar\n  /dev/tondo_odrive\n  /dev/input/tondo_joystick\n'
