#!/usr/bin/env bash
# Build and smoke-test only the collision packages. No robot devices are used.
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
PYTHONPATH="$ROOT/ros2_ws/src/tondo_collision_detect${PYTHONPATH:+:$PYTHONPATH}" \
  python3 -m unittest discover -s ros2_ws/src/tondo_collision_detect/test -v
if command -v docker >/dev/null 2>&1; then
  echo "==> Building base and collision images"
  docker compose -f "$ROOT/docker/compose.yaml" --profile drive build tondo_description
  docker compose -f "$ROOT/docker/compose.yaml" --profile collision build \
    --build-arg "USER_UID=${USER_UID:-1000}" \
    --build-arg "USER_GID=${USER_GID:-1000}" collision
  echo "==> Validating ROS package discovery in collision image"
  docker create --network host --name "tondo-collision-prefix-$$" tondo-collision:${TONDO_IMAGE_TAG:-jazzy} \
    bash -lc '. /opt/ros/jazzy/setup.bash && . /ros2_ws/collision_install/setup.bash && ros2 pkg prefix tondo_collision_detect && ros2 pkg prefix tondo_collision_interfaces'
  docker start -a "tondo-collision-prefix-$$"
  docker rm "tondo-collision-prefix-$$"
  echo "==> Running synthetic ROS integration test in an isolated Docker network"
  test_image="tondo-collision-test:${TONDO_IMAGE_TAG:-jazzy}"
  docker build --network none -f - -t "$test_image" "$ROOT" <<'DOCKERFILE'
FROM tondo-collision:jazzy
USER root
COPY ros2_ws/src/tondo_collision_detect/test /ros2_ws/collision_src/tondo_collision_detect/test
USER 1000:1000
CMD ["python3", "/ros2_ws/collision_src/tondo_collision_detect/test/test_ros_node.py", "-v"]
DOCKERFILE
  docker create --network none --name "tondo-collision-test-$$" "$test_image"
  docker start -a "tondo-collision-test-$$"
  docker rm "tondo-collision-test-$$"
  docker rmi "$test_image"
  echo "==> Checking --once startup and cleanup (no publishers required)"
  docker create --network none --name "tondo-collision-once-$$" tondo-collision:${TONDO_IMAGE_TAG:-jazzy} \
    bash -lc '. /opt/ros/jazzy/setup.bash && . /ros2_ws/collision_install/setup.bash && ros2 run tondo_collision_detect collision_detect --once'
  docker start -a "tondo-collision-once-$$"
  docker rm "tondo-collision-once-$$"
  echo "==> Checking SIGTERM cleanup (no publishers required)"
  docker create --network none --name "tondo-collision-sigterm-$$" tondo-collision:${TONDO_IMAGE_TAG:-jazzy} \
    bash -lc '. /opt/ros/jazzy/setup.bash && . /ros2_ws/collision_install/setup.bash && ros2 run tondo_collision_detect collision_detect'
  docker start "tondo-collision-sigterm-$$"
  sleep 2
  docker stop --time 5 "tondo-collision-sigterm-$$"
  docker logs "tondo-collision-sigterm-$$"
  docker rm "tondo-collision-sigterm-$$"
else
  echo "Docker not found; skipped image build (host unit tests passed)." >&2
fi
echo "==> Unit tests passed; no robot hardware accessed."
