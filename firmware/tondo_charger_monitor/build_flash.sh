#!/usr/bin/env bash
# Build/flash script for the Tondo charger monitor firmware.
#
# Usage:
#   build_flash.sh [build|flash]
#
#   build  compile only (default)
#   flash  compile and upload to the board
#
# Environment:
#   FQBN  board FQBN, default: arduino:avr:uno
#         Nano alternatives:
#           FQBN=arduino:avr:nano
#           FQBN=arduino:avr:nano:cpu=atmega328old
#   PORT  serial port for flashing, default: the stable by-id path
#
# arduino-cli is taken from PATH or from ~/.local/bin.
# Build artifacts go to a throwaway directory under /tmp, never into the repo.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SKETCH="$SCRIPT_DIR/tondo_charger_monitor.ino"

FQBN="${FQBN:-arduino:avr:uno}"
PORT="${PORT:-/dev/serial/by-id/usb-1a86_USB2.0-Serial-if00-port0}"

if command -v arduino-cli >/dev/null 2>&1; then
  ARDUINO_CLI="$(command -v arduino-cli)"
elif [[ -x "$HOME/.local/bin/arduino-cli" ]]; then
  ARDUINO_CLI="$HOME/.local/bin/arduino-cli"
else
  echo "error: arduino-cli not found (looked in PATH and ~/.local/bin)" >&2
  exit 1
fi

ACTION="${1:-build}"
case "$ACTION" in
  build)
    BUILD_DIR="$(mktemp -d /tmp/tondo_charger_monitor.XXXXXX)"
    trap 'rm -rf "$BUILD_DIR"' EXIT
    "$ARDUINO_CLI" compile --fqbn "$FQBN" --build-path "$BUILD_DIR" "$SKETCH"
    ;;
  flash)
    BUILD_DIR="$(mktemp -d /tmp/tondo_charger_monitor.XXXXXX)"
    trap 'rm -rf "$BUILD_DIR"' EXIT
    "$ARDUINO_CLI" compile --fqbn "$FQBN" --build-path "$BUILD_DIR" "$SKETCH"
    "$ARDUINO_CLI" upload --fqbn "$FQBN" --port "$PORT" --input-dir "$BUILD_DIR"
    ;;
  *)
    echo "usage: $0 [build|flash]" >&2
    exit 2
    ;;
esac
