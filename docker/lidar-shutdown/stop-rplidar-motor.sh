#!/usr/bin/env bash
# Ferma il motore RPLidar allo spegnimento (chiamato da ExecStop).
C="${RPLIDAR_CONTAINER:-docker-rplidar-1}"
log() { printf '[lidar-shutdown] %s\n' "$*"; }
if docker inspect -f '{{.State.Running}}' "$C" 2>/dev/null | grep -qx true; then
  log "stop_motor su $C"
  timeout 10 docker exec "$C" bash -c 'source /opt/ros/jazzy/setup.bash; ros2 service call /stop_motor std_srvs/srv/Empty {}' || log "stop_motor fallito"
  sleep 2
  log "docker stop $C"
  docker stop --time 3 "$C" || true
else
  log "$C non attivo"
fi
exit 0
