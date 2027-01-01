#!/usr/bin/env bash
# Tondo robot v3 — Compose helper.
#
#   ./docker/tondo.sh build  [profiles...]  Build the images a profile set needs
#   ./docker/tondo.sh up     [profiles...]  Start the stack (detached)
#   ./docker/tondo.sh down                  Stop and remove the stack
#   ./docker/tondo.sh logs   [service...]   Follow logs
#   ./docker/tondo.sh ps                    List services
#   ./docker/tondo.sh config [profiles...]  Render the resolved Compose file
#   ./docker/tondo.sh help
#   EKF: PUBLISH_ODOM_TF=false ./docker/tondo.sh up drive ekf
#
# Profiles: drive lidar kinect nav ekf voice dev ('all' = drive lidar kinect nav
# voice). Omitting them selects "drive lidar". EKF non si attiva con 'all'.

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(dirname -- "$SCRIPT_DIR")"
COMPOSE_FILE="$SCRIPT_DIR/compose.yaml"
ENV_FILE="$REPO_ROOT/.env"
[[ -f "$ENV_FILE" ]] || ENV_FILE="$REPO_ROOT/.env.example"

DEFAULT_PROFILES=(drive lidar)
ALL_PROFILES=(drive lidar kinect nav voice)

usage() {
  sed -n '3,13p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
}

# Compose always runs from the repo root with the project env file, so relative
# build contexts and ../ros2_ws/src bind mounts resolve the same way everywhere.
compose() {
  (cd "$REPO_ROOT" && docker compose --env-file "$ENV_FILE" -f "$COMPOSE_FILE" "$@")
}

# One profile per line: expands 'all', falls back to DEFAULT_PROFILES.
expand_profiles() {
  local -a requested=("$@")
  ((${#requested[@]})) || requested=("${DEFAULT_PROFILES[@]}")

  local profile
  for profile in "${requested[@]}"; do
    case "$profile" in
      all) printf '%s\n' "${ALL_PROFILES[@]}" ;;
      *) printf '%s\n' "$profile" ;;
    esac
  done
}

# --profile flags for each requested profile.
profile_flags() {
  local profile
  for profile in "$@"; do
    printf -- '--profile\n%s\n' "$profile"
  done
}

# tondo-base is built first (via tondo_description) because the Kinect image is
# FROM tondo-base; the second pass then only has tondo-kinect left to do.
build_images() {
  local -a build_args=()
  local profile
  for profile in "$@"; do
    build_args+=("--profile" "$profile")
  done

  echo "==> Building tondo-base:${TONDO_IMAGE_TAG:-jazzy}"
  compose --profile drive build \
    --build-arg "USER_UID=${USER_UID:-1000}" \
    --build-arg "USER_GID=${USER_GID:-1000}" \
    tondo_description

  if ((${#build_args[@]})); then
    echo "==> Building images for profiles: $*"
    compose "${build_args[@]}" build \
      --build-arg "USER_UID=${USER_UID:-1000}" \
      --build-arg "USER_GID=${USER_GID:-1000}"
  fi
}

action="${1:-help}"
if (($# > 0)); then shift; fi

case "$action" in
  help | -h | --help) usage; exit 0 ;;
esac

if ! command -v docker >/dev/null 2>&1; then
  echo "tondo.sh: docker is not installed or not in PATH" >&2
  exit 1
fi

if [[ ! -f "$ENV_FILE" ]]; then
  echo "tondo.sh: no $REPO_ROOT/.env (copy .env.example) and no .env.example" >&2
  exit 1
fi

# The env file is generated from .env.example, so sourcing it is safe and lets
# the build forward USER_UID/USER_GID to the Dockerfile.
set -a
# shellcheck source=/dev/null
. "$ENV_FILE"
set +a

# With the ekf profile, the EKF node owns odom -> base_footprint TF: diff_drive_bridge
# must not publish it. Set PUBLISH_ODOM_TF=false unless the user explicitly chose.
if [[ "$action" == "up" || "$action" == "config" ]]; then
  for profile in "$@"; do
    if [[ "$profile" == "ekf" ]]; then
      export PUBLISH_ODOM_TF=false
      break
    fi
  done
fi

case "$action" in
  build)
    mapfile -t profiles < <(expand_profiles "$@")
    build_images "${profiles[@]}"
    ;;
  up)
    mapfile -t profiles < <(expand_profiles "$@")
    mapfile -t flags < <(profile_flags "${profiles[@]}")
    compose "${flags[@]}" up -d
    ;;
  down)
    compose down
    ;;
  logs)
    compose logs -f "$@"
    ;;
  ps)
    compose ps --all
    ;;
  config)
    mapfile -t profiles < <(expand_profiles "$@")
    mapfile -t flags < <(profile_flags "${profiles[@]}")
    compose "${flags[@]}" config
    ;;
  *)
    echo "tondo.sh: unknown command '$action'" >&2
    echo >&2
    usage >&2
    exit 2
    ;;
esac
