#!/usr/bin/env bash
# Gazebo + robot server in a rootless podman container, for machines with no Docker or ROS (the course GPU box).
#
#   podman build -f docker/Dockerfile.sim -t tb3-dreamer-sim .   # once (and after Dockerfile changes)
#   bash scripts/sim/podman_sim.sh up [port]      # robot server on port 5556 by default (5555 = real robot tunnel)
#   bash scripts/sim/podman_sim.sh status
#   bash scripts/sim/podman_sim.sh down
#
# The trainer runs outside the container, in .venv on the GPU:
#   TB3_REMOTE_HOST=127.0.0.1 TB3_REMOTE_PORT=5556 .venv/bin/python scripts/teleop_check.py
#   TB3_REMOTE_HOST=127.0.0.1 TB3_REMOTE_PORT=5556 .venv/bin/python scripts/train_dreamer.py --configs tb3 tb3_gazebo ...
# tb3_dreamer/, configs/ and scripts/ are mounted from this checkout, so code changes need no rebuild; runs/ is
# shared for logs. The container sits in its own tmux session, so it survives logging out of SSH.
set -euo pipefail
cd "$(dirname "$0")/../.."
REPO="$PWD"
NAME="${DD_SIM_NAME:-dd-sim}"
PORT="${2:-${DD_SIM_PORT:-5556}}"
DOMAIN="${DD_SIM_DOMAIN:-47}"      # ROS domain inside the container; DDS is also localhost-only
LOG="$REPO/runs/${NAME}.log"

die() { echo "XX $*" >&2; exit 1; }
port_open() { ss -ltnH "sport = :$PORT" 2>/dev/null | grep -q .; }

cmd_up() {
  tmux has-session -t "=$NAME" 2>/dev/null && die "already running (tmux session '$NAME'); run 'down' first"
  port_open && die "port $PORT is already in use"
  podman image exists tb3-dreamer-sim || die "no tb3-dreamer-sim image; build it first (see the top of this file)"
  mkdir -p "$REPO/runs"
  podman rm -f "$NAME" >/dev/null 2>&1 || true
  tmux new-session -d -s "$NAME" "podman run --rm --init --name $NAME --network host \
    -e ROS_DOMAIN_ID=$DOMAIN -e ROS_LOCALHOST_ONLY=1 -e GAZEBO_MASTER_URI=http://localhost:$((11345 + DOMAIN)) \
    -e DD_SIM_WORLD=${DD_SIM_WORLD:-arena.world} \
    -e DD_SIM_SERVER_CONFIG=${DD_SIM_SERVER_CONFIG:-configs/robot_server/gazebo.yaml} \
    -e DD_SIM_OBSTACLES=${DD_SIM_OBSTACLES:-} \
    -v $REPO/tb3_dreamer:/work/tb3_dreamer:ro -v $REPO/configs:/work/configs:ro \
    -v $REPO/scripts:/work/scripts:ro -v $REPO/runs:/work/runs \
    tb3-dreamer-sim bash /work/scripts/sim/in_container.sh $PORT > $LOG 2>&1"
  echo "==> starting Gazebo + robot server in container '$NAME' (log: runs/${NAME}.log)"
  for _ in $(seq 1 120); do
    port_open && grep -q "robot server listening" "$LOG" 2>/dev/null && break
    tmux has-session -t "=$NAME" 2>/dev/null || die "container exited; see runs/${NAME}.log"
    sleep 1
  done
  port_open || die "robot server did not come up within 120 s; see runs/${NAME}.log"
  if grep -q "no scan/pose received" "$LOG"; then
    echo "!! robot server is up but saw no /scan or /odom: Gazebo may not be running (see runs/${NAME}.log)"
  fi
  echo "==> sim robot server listening on port $PORT"
}

cmd_status() {
  if tmux has-session -t "=$NAME" 2>/dev/null; then echo "container: running ('$NAME')"; else echo "container: not running"; fi
  if port_open; then echo "port $PORT: listening"; else echo "port $PORT: closed"; fi
  podman exec "$NAME" pgrep -x gzserver >/dev/null 2>&1 && echo "gzserver: running" || echo "gzserver: not running"
  tail -n 3 "$LOG" 2>/dev/null | cut -c1-160
}

cmd_down() {
  podman stop -t 15 "$NAME" >/dev/null 2>&1 || true
  for _ in $(seq 1 20); do tmux has-session -t "=$NAME" 2>/dev/null || break; sleep 1; done
  tmux kill-session -t "=$NAME" 2>/dev/null || true
  podman rm -f "$NAME" >/dev/null 2>&1 || true
  echo "==> stopped"
}

case "${1:-}" in
  up) cmd_up ;;
  status) cmd_status ;;
  down) cmd_down ;;
  *) sed -n '2,8p' "$0"; exit 1 ;;
esac
