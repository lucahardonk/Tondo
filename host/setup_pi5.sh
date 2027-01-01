#!/usr/bin/env bash
#
# setup_pi5.sh - provision the Tondo robot host (Raspberry Pi 5, ARM64).
#
# Part of the tondoV3 refactor (Module 4: host bring-up).
#
# What it does, in order:
#   1. detects the OS / architecture and decides what to install
#   2. Docker Engine + Compose plugin      (every supported OS)
#   3. ROS 2 Jazzy from the official apt repo (Ubuntu 24.04 "noble" only)
#   4. adds the runtime user to the device groups
#   5. installs the Tondo udev rules and the gspca_kinect blacklist
#
# The script is idempotent: existing packages, users, groups and config files
# are detected and skipped, so it can be re-run after every change to the
# hardware or compose stack.
#
# Run it as:  sudo ./host/setup_pi5.sh
# (--dry-run is the one mode that does not need root.)

set -euo pipefail

# --- paths -------------------------------------------------------------------

readonly SCRIPT_SRC="${BASH_SOURCE[0]}"
SCRIPT_DIR="$(cd -- "$(dirname -- "$SCRIPT_SRC")" && pwd -P)"
readonly SCRIPT_DIR
readonly SCRIPT_NAME="${SCRIPT_SRC##*/}"

readonly UDEV_SRC="$SCRIPT_DIR/udev/99-tondo.rules"
readonly UDEV_DST="/etc/udev/rules.d/99-tondo.rules"
readonly BLACKLIST_SRC="$SCRIPT_DIR/modprobe/blacklist-kinect.conf"
readonly BLACKLIST_DST="/etc/modprobe.d/blacklist-kinect.conf"

# --- package sets ------------------------------------------------------------

# Compose ships as the docker-compose-plugin apt package, which is what the
# tondo.sh wrapper calls ("docker compose"), so no standalone binary is used.
readonly DOCKER_PKGS=(docker-ce docker-ce-cli containerd.io docker-compose-plugin)
readonly ROS_PKGS=(
  ros-jazzy-ros-base
  ros-jazzy-rmw-cyclonedds-cpp
  python3-colcon-common-extensions
  python3-rosdep
)
readonly DOCKER_KEYRING="/etc/apt/keyrings/docker.gpg"
readonly DOCKER_APT_LIST="/etc/apt/sources.list.d/docker.list"
readonly ROS_KEYRING="/usr/share/keyrings/ros-archive-keyring.gpg"
readonly ROS_APT_LIST="/etc/apt/sources.list.d/ros2.list"

# docker   -> talk to the daemon without sudo
# video    -> /dev/video*, /dev/vchiq (camera pipelines)
# audio    -> ALSA capture (Kinect mic array)
# dialout  -> /dev/ttyUSB*, /dev/ttyACM* (RPLIDAR, ODrive)
# input    -> /dev/input/js* (teleop gamepad)
# plugdev  -> raw libusb (Kinect, ODrive)
readonly DEVICE_GROUPS=(docker video audio dialout input plugdev)

# --- state -------------------------------------------------------------------

DRY_RUN=0
DOCKER_ONLY=0
NATIVE_ROS=0
INSTALL_DOCKER=0
INSTALL_ROS=0
APT_UPDATED=0
OS_ID="unknown"
OS_LIKE=""
OS_CODENAME="unknown"
OS_VERSION="unknown"
OS_LABEL="unknown"
ARCH="unknown"
TARGET_USER=""

# --- output helpers ----------------------------------------------------------

if [[ -t 1 ]]; then
  C_RESET=$'\033[0m'
  C_BOLD=$'\033[1m'
  C_WARN=$'\033[33m'
  C_ERR=$'\033[31m'
else
  C_RESET=""
  C_BOLD=""
  C_WARN=""
  C_ERR=""
fi

step() { printf '\n%s==> %s%s\n' "$C_BOLD" "$*" "$C_RESET"; }
info() { printf '    %s\n' "$*"; }
warn() { printf '%swarning:%s %s\n' "$C_WARN" "$C_RESET" "$*" >&2; }
die() {
  printf '%serror:%s %s\n' "$C_ERR" "$C_RESET" "$*" >&2
  exit 1
}

# Run a command, or only print it when --dry-run is active.
run() {
  if [[ "$DRY_RUN" -eq 1 ]]; then
    printf '    [dry-run] %s\n' "$*"
    return 0
  fi
  "$@"
}

# --- apt helpers -------------------------------------------------------------

apt_update() {
  if [[ "$APT_UPDATED" -eq 1 ]]; then
    return 0
  fi
  APT_UPDATED=1
  run apt-get update
}

# Install the packages given as arguments, skipping the ones dpkg already
# reports as installed (that is what makes re-runs cheap).
install_apt_packages() {
  local -a missing=()
  local pkg
  for pkg in "$@"; do
    if dpkg -s "$pkg" >/dev/null 2>&1; then
      info "already installed: $pkg"
    else
      missing+=("$pkg")
    fi
  done

  if ((${#missing[@]} == 0)); then
    return 0
  fi

  apt_update
  run env DEBIAN_FRONTEND=noninteractive \
    apt-get install -y --no-install-recommends "${missing[@]}"
}

# Download an apt signing key. A bare PiOS image ships neither curl nor wget,
# so bootstrap curl before using it.
fetch_key() {
  local url="$1"
  local dest="$2"
  local tmp
  if ! command -v curl >/dev/null 2>&1; then
    install_apt_packages ca-certificates curl
  fi
  tmp="$(mktemp)"
  run curl -fsSL "$url" -o "$tmp"
  run install -m 0755 -d "$(dirname "$dest")"
  run install -m 0644 "$tmp" "$dest"
  rm -f "$tmp"
}

# Write a single-line apt source file, leaving an identical file untouched.
write_apt_list() {
  local dest="$1"
  local line="$2"
  if [[ -f "$dest" ]] && [[ "$(cat "$dest")" == "$line" ]]; then
    info "apt source already configured: $dest"
    return 0
  fi
  info "apt source: $line"
  if [[ "$DRY_RUN" -eq 1 ]]; then
    printf '    [dry-run] write %s\n' "$dest"
    return 0
  fi
  printf '%s\n' "$line" | tee "$dest" >/dev/null
}

# --- installers --------------------------------------------------------------

docker_already_installed() {
  command -v docker >/dev/null 2>&1 && docker compose version >/dev/null 2>&1
}

install_docker() {
  step "Docker Engine + Compose plugin"

  if docker_already_installed; then
    info "docker and 'docker compose' are already available - skipping"
    return 0
  fi

  install_apt_packages ca-certificates curl gnupg

  if [[ -f "$DOCKER_KEYRING" ]]; then
    info "apt signing key already present: $DOCKER_KEYRING"
  else
    fetch_key "https://download.docker.com/linux/debian/gpg" "$DOCKER_KEYRING"
  fi

  # Ubuntu has its own Docker repo; Raspberry Pi OS and the other Debian
  # derivatives must use the Debian one, whose suites match their codename.
  local repo="debian"
  if [[ "$OS_ID" == "ubuntu" ]]; then
    repo="ubuntu"
  fi

  local arch
  arch="$(dpkg --print-architecture 2>/dev/null || printf 'arm64')"

  write_apt_list "$DOCKER_APT_LIST" \
    "deb [arch=$arch signed-by=$DOCKER_KEYRING] https://download.docker.com/linux/$repo $OS_CODENAME stable"

  install_apt_packages "${DOCKER_PKGS[@]}"

  # Enable the daemon without assuming systemd is PID 1 (containers, WSL).
  if command -v systemctl >/dev/null 2>&1 && [[ -d /run/systemd/system ]]; then
    run systemctl enable --now docker
  else
    info "no systemd detected - start dockerd manually or let the compose stack do it"
  fi
}

install_ros2() {
  step "ROS 2 Jazzy (native)"

  if dpkg -s ros-jazzy-ros-base >/dev/null 2>&1; then
    info "ros-jazzy-ros-base is already installed - skipping"
    return 0
  fi

  install_apt_packages ca-certificates curl

  if [[ -f "$ROS_KEYRING" ]]; then
    info "apt signing key already present: $ROS_KEYRING"
  else
    fetch_key "https://raw.githubusercontent.com/ros/rosdistro/master/ros.key" "$ROS_KEYRING"
  fi

  local arch
  arch="$(dpkg --print-architecture 2>/dev/null || printf 'arm64')"

  write_apt_list "$ROS_APT_LIST" \
    "deb [arch=$arch signed-by=$ROS_KEYRING] http://packages.ros.org/ros2/ubuntu $OS_CODENAME"

  install_apt_packages "${ROS_PKGS[@]}"

  # rosdep init is not idempotent on its own - it refuses to overwrite the list.
  if [[ -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
    info "rosdep already initialised"
  else
    run rosdep init
  fi
  run rosdep update
}

# --- host configuration ------------------------------------------------------

resolve_target_user() {
  # Under sudo, SUDO_USER is the human who actually needs the group membership;
  # $USER may be unset entirely (cron, CI), so fall back to the uid's name.
  TARGET_USER="${SUDO_USER:-${USER:-$(id -un)}}"
}

ensure_groups() {
  step "User and groups"

  info "target user: $TARGET_USER"

  local group
  for group in "${DEVICE_GROUPS[@]}"; do
    if ! getent group "$group" >/dev/null 2>&1; then
      info "creating missing group: $group"
      run groupadd --system "$group"
    fi
    if id -nG "$TARGET_USER" 2>/dev/null | tr ' ' '\n' | grep -qx "$group"; then
      info "already a member: $TARGET_USER::$group"
    else
      run usermod -aG "$group" "$TARGET_USER"
    fi
  done
}

install_udev_rules() {
  step "udev rules"

  if [[ ! -f "$UDEV_SRC" ]]; then
    die "missing $UDEV_SRC - the repository checkout looks incomplete."
  fi

  if [[ -f "$UDEV_DST" ]] && cmp -s "$UDEV_SRC" "$UDEV_DST"; then
    info "already up to date: $UDEV_DST"
    return 0
  fi

  run install -m 0644 "$UDEV_SRC" "$UDEV_DST"
  run udevadm control --reload-rules
  run udevadm trigger
}

install_kinect_blacklist() {
  step "Kinect driver blacklist"

  if [[ ! -f "$BLACKLIST_SRC" ]]; then
    die "missing $BLACKLIST_SRC - the repository checkout looks incomplete."
  fi

  if [[ -f "$BLACKLIST_DST" ]] && cmp -s "$BLACKLIST_SRC" "$BLACKLIST_DST"; then
    info "already up to date: $BLACKLIST_DST"
  else
    run install -m 0644 "$BLACKLIST_SRC" "$BLACKLIST_DST"
  fi

  # blacklist= only affects auto-loading, so drop an already-loaded module too.
  if lsmod 2>/dev/null | awk '{print $1}' | grep -qx "gspca_kinect"; then
    info "gspca_kinect is loaded - unloading it so libfreenect can claim the device"
    run modprobe -r gspca_kinect || true
  else
    info "gspca_kinect is not loaded"
  fi
}

# --- planning ----------------------------------------------------------------

usage() {
  cat <<EOF
${SCRIPT_NAME} - provision a Raspberry Pi 5 host for the Tondo robot (tondoV3)

USAGE
  sudo ./${SCRIPT_NAME} [OPTIONS]
  ./${SCRIPT_NAME} --dry-run [OPTIONS]        # no root required

OPTIONS
  --dry-run       Print every action instead of performing it. Also skips the
                  root check, so it is safe to audit from any shell.
  --docker-only   Docker Engine + Compose plugin + device groups + udev and
                  modprobe setup. Skips the native ROS 2 install even on
                  Ubuntu 24.04 (use this when ROS runs in a container).
  --native-ros    Force the native ROS 2 Jazzy install. Only supported on
                  Ubuntu 24.04 (noble); on any other OS the script stops with
                  an error instead of installing ROS from source. Skips the
                  Docker install.
  -h, --help      Show this help and exit.

BEHAVIOUR BY HOST OS
  Ubuntu 24.04 (noble)   ROS 2 Jazzy (native, official apt repo)
                         + Docker Engine + Compose plugin
  Raspberry Pi OS / Debian (bookworm, trixie, ...)
                         Docker Engine + Compose plugin
                         (ROS 2 runs in containers - see docker/)

EXAMPLES
  sudo ./${SCRIPT_NAME}                  # full bring-up for this host
  sudo ./${SCRIPT_NAME} --dry-run        # audit what would change
  sudo ./${SCRIPT_NAME} --docker-only    # containerised ROS 2 only

After a real run the group changes need a fresh login (see the summary the
script prints).
EOF
}

detect_platform() {
  ARCH="$(uname -m)"

  if [[ -r /etc/os-release ]]; then
    # shellcheck disable=SC1091  # os-release is a sourced shell fragment
    . /etc/os-release
    OS_ID="${ID:-unknown}"
    OS_LIKE="${ID_LIKE:-}"
    OS_CODENAME="${VERSION_CODENAME:-unknown}"
    OS_VERSION="${VERSION_ID:-unknown}"
  fi

  if [[ -n "${PRETTY_NAME:-}" ]]; then
    OS_LABEL="$PRETTY_NAME"
  else
    OS_LABEL="$OS_ID $OS_VERSION ($OS_CODENAME)"
  fi

  step "Platform"
  info "os:    $OS_LABEL"
  info "arch:  $ARCH"

  if [[ "$ARCH" != "aarch64" ]]; then
    local message="expected aarch64 (Raspberry Pi 5). Prebuilt ROS 2 and Docker arm64 packages may not match this machine."
    if [[ "$DRY_RUN" -eq 1 ]]; then
      warn "$message"
    else
      die "$message Re-run with --dry-run to preview without changing anything."
    fi
  fi
}

plan_workload() {
  if [[ "$OS_ID" == "ubuntu" && "$OS_CODENAME" == "noble" ]]; then
    if [[ "$DOCKER_ONLY" -eq 1 ]]; then
      INSTALL_DOCKER=1
      info "plan: Docker Engine + Compose plugin (native ROS 2 skipped by --docker-only)"
    elif [[ "$NATIVE_ROS" -eq 1 ]]; then
      INSTALL_ROS=1
      info "plan: native ROS 2 Jazzy (Docker skipped by --native-ros)"
    else
      INSTALL_DOCKER=1
      INSTALL_ROS=1
      info "plan: native ROS 2 Jazzy + Docker Engine + Compose plugin"
    fi
    return 0
  fi

  # Jazzy is a Ubuntu 24.04 release; there is no apt package for it elsewhere.
  if [[ "$NATIVE_ROS" -eq 1 ]]; then
    die "native ROS 2 Jazzy needs Ubuntu 24.04 (noble), but this host is '$OS_LABEL'. Use --docker-only and run ROS 2 in containers, or re-run on a noble image."
  fi

  case "$OS_ID $OS_LIKE" in
    *debian* | *ubuntu* | *raspbian*)
      INSTALL_DOCKER=1
      if [[ "$DOCKER_ONLY" -eq 1 ]]; then
        info "--docker-only is already this host's default: no Jazzy apt packages exist for '$OS_CODENAME'"
      fi
      info "plan: Docker Engine + Compose plugin (ROS 2 runs in containers)"
      ;;
    *)
      local message="unsupported OS '$OS_LABEL' - expected Ubuntu 24.04 (noble) or a Debian derivative (Raspberry Pi OS, bookworm, trixie)."
      if [[ "$DRY_RUN" -eq 1 ]]; then
        warn "$message"
        INSTALL_DOCKER=1
      else
        die "$message"
      fi
      ;;
  esac
}

# --- summary -----------------------------------------------------------------

print_summary() {
  step "Summary"

  if [[ "$DRY_RUN" -eq 1 ]]; then
    info "dry run only - nothing was changed on this system."
  else
    info "host provisioning finished."
  fi

  printf '\n'
  info "  runtime user      $TARGET_USER"
  info "  docker installed  $([[ "$INSTALL_DOCKER" -eq 1 ]] && printf 'yes' || printf 'skipped')"
  info "  ros 2 installed   $([[ "$INSTALL_ROS" -eq 1 ]] && printf 'yes' || printf 'skipped')"
  info "  udev rules        $UDEV_DST"
  info "  kinect blacklist  $BLACKLIST_DST"
  printf '\n'
  info "NEXT STEPS"
  info "  1. activate the new groups:  newgrp docker   (or just log out and back in)"
  info "     check with:              id && docker run --rm hello-world"
  info "  2. create the compose env file at the repo root, e.g. ./.env:"
  info "       TONDO_USER=$TARGET_USER"
  info "       TONDO_UID=$(id -u "$TARGET_USER" 2>/dev/null || printf '%s' "${SUDO_UID:-1000}")"
  info "       TONDO_GID=$(id -g "$TARGET_USER" 2>/dev/null || printf '%s' "${SUDO_GID:-1000}")"
  info "       ROS_DOMAIN_ID=42"
  info "       RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"
  info "  3. replug the Kinect and confirm gspca_kinect stayed unloaded:"
  info "       lsmod | grep gspca_kinect || echo free"
  info "  4. bring up the drive stack:  ./docker/tondo.sh up drive"
}

# --- entry point -------------------------------------------------------------

parse_args() {
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --dry-run)
        DRY_RUN=1
        ;;
      --docker-only)
        DOCKER_ONLY=1
        ;;
      --native-ros)
        NATIVE_ROS=1
        ;;
      -h | --help)
        usage
        exit 0
        ;;
      *)
        printf '%serror:%s unknown option: %s\n\n' "$C_ERR" "$C_RESET" "$1" >&2
        usage >&2
        exit 2
        ;;
    esac
    shift
  done

  if [[ "$DOCKER_ONLY" -eq 1 && "$NATIVE_ROS" -eq 1 ]]; then
    die "--docker-only and --native-ros are mutually exclusive: pick one runtime."
  fi
}

require_root() {
  if [[ "$DRY_RUN" -eq 1 ]]; then
    return 0
  fi
  if [[ "$(id -u)" -ne 0 ]]; then
    die "this script changes the system; re-run with sudo (or use --dry-run to preview)."
  fi
}

main() {
  parse_args "$@"
  require_root
  resolve_target_user
  detect_platform
  plan_workload

  if [[ "$INSTALL_DOCKER" -eq 1 ]]; then
    install_docker
  fi
  if [[ "$INSTALL_ROS" -eq 1 ]]; then
    install_ros2
  fi

  ensure_groups
  install_udev_rules
  install_kinect_blacklist

  print_summary
}

main "$@"
