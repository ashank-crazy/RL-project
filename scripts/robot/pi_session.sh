#!/usr/bin/env bash
# Run our robot server on the shared TurtleBot3 without touching the other group's setup.
#
#   bash scripts/robot/pi_session.sh start [--motors] [-- <robot server args>]   # server + watchdog
#   bash scripts/robot/pi_session.sh stop        # stop the server, publish zero velocity, motors off
#   bash scripts/robot/pi_session.sh status
#   bash scripts/robot/pi_session.sh motors on|off
#   bash scripts/robot/pi_session.sh attach      # open the server's tmux window (manual resets need Enter)
#
# Example: bash scripts/robot/pi_session.sh start --motors -- --set real.auto_reset.mode=manual
#
# On this robot the drivers are started at boot by another group's services (EventMonitor, renamed Meridian
# on 2026-12-04), and ROS stays on the Pi (localhost-only DDS; Fast DDS since 2026-12-04, CycloneDDS before).
# This script reads their ROS settings from the running TurtleBot3
# driver process and sets them only in its own processes. It never edits their files, services, Docker
# containers, ~/.bashrc or ~/turtlebot3_ws. See docs/robot.md ("Shared robot").
#
# The drivers keep executing the last /cmd_vel forever, so every session also runs a watchdog
# (tb3_dreamer/robot_server/watchdog.py) that stops the robot if the server dies or goes silent.
set -euo pipefail
cd "$(dirname "$0")/../.."
REPO="$PWD"
SESSION="${DAYDREAMER_TMUX_SESSION:-daydreamer}"
WATCH_SESSION="$SESSION-watchdog"
STATE="$REPO/runs/.pi_session_logdir"   # runs/ is gitignored
PORT="${DAYDREAMER_PORT:-5555}"

die() { echo "XX $*" >&2; exit 1; }
info() { echo "==> $*"; }

fastdds_loopback_profile() {
  # Their drivers run Fast DDS on 127.0.0.1 only. The loopback interface has no multicast, so participants find
  # each other only through unicast "initial peers", and by default those cover participant slots 0-3 only.
  # Two participants in slots 4 and up never meet: after a reboot on 2026-12-06 the driver came up in slot 6
  # and our server in slot 8, and the server saw the topics but got no data. So our processes announce
  # themselves to slots 0-31; the driver answers the first announcement it receives. Our file, under runs/.
  local file="$REPO/runs/fastdds_loopback_peers.xml" domain="${ROS_DOMAIN_ID:-0}" peers="" i
  for ((i = 0; i < 32; i++)); do
    peers+="<locator><udpv4><address>127.0.0.1</address><port>$((7410 + 250 * domain + 2 * i))</port></udpv4></locator>"
  done
  mkdir -p "$REPO/runs"
  cat > "$file.$$" <<XML
<?xml version="1.0" encoding="UTF-8"?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors><transport_descriptor><transport_id>daydreamer_loopback</transport_id><type>UDPv4</type>
    <interfaceWhiteList><address>127.0.0.1</address></interfaceWhiteList></transport_descriptor></transport_descriptors>
  <participant profile_name="daydreamer_loopback" is_default_profile="true"><rtps>
    <builtin><initialPeersList>$peers</initialPeersList></builtin>
    <userTransports><transport_id>daydreamer_loopback</transport_id></userTransports>
    <useBuiltinTransports>false</useBuiltinTransports>
  </rtps></participant>
</profiles>
XML
  mv -f "$file.$$" "$file"
  export FASTRTPS_DEFAULT_PROFILES_FILE="$file"
  # The profile already keeps us on 127.0.0.1. With ROS_LOCALHOST_ONLY set, rmw would add its own 4-slot setup.
  unset ROS_LOCALHOST_ONLY
}

ros_env() {
  # Copy the ROS settings of the running TurtleBot3 driver into this process only.
  local pid line setup
  pid=$(pgrep -u "$(id -u)" -f '/turtlebot3_ros( |$)' | head -n1 || true)
  [[ -n "$pid" ]] || die "the TurtleBot3 driver (turtlebot3_ros) is not running; its bringup service must be up first"
  # Start clean, so settings from our own shell (~/.bashrc says domain 32) never mix with the driver's.
  unset ROS_DOMAIN_ID ROS_LOCALHOST_ONLY RMW_IMPLEMENTATION CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
  while IFS= read -r line; do
    case "$line" in
      ROS_DOMAIN_ID=*|ROS_LOCALHOST_ONLY=*|RMW_IMPLEMENTATION=*|CYCLONEDDS_URI=*|TURTLEBOT3_MODEL=*|LDS_MODEL=*)
        export "${line?}" ;;
    esac
  done < <(tr '\0' '\n' < "/proc/$pid/environ")
  export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"   # the Humble default, as the driver uses
  if [[ "$RMW_IMPLEMENTATION" == rmw_fastrtps_cpp && "${ROS_LOCALHOST_ONLY:-0}" == 1 ]]; then
    fastdds_loopback_profile
  fi
  setup=$(ls /opt/ros/*/setup.bash 2>/dev/null | head -n1 || true)
  [[ -n "$setup" ]] || die "no ROS 2 install under /opt/ros"
  set +u
  # shellcheck disable=SC1090
  source "$setup"
  # Their workspace provides turtlebot3_msgs (for status only); sourcing it reads it and changes nothing.
  if [[ -f "$HOME/turtlebot3_ws/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "$HOME/turtlebot3_ws/install/setup.bash"
  fi
  set -u
}

server_running() { tmux has-session -t "=$SESSION" 2>/dev/null; }
watchdog_running() { tmux has-session -t "=$WATCH_SESSION" 2>/dev/null; }
port_open() { ss -ltnH "sport = :$PORT" 2>/dev/null | grep -q .; }
server_pid() { pgrep -u "$(id -u)" -nf 'python3 -m tb3_dreamer.robot_server( |$)' || true; }

cmd_motors() {
  local data
  case "${1:-}" in on) data=true ;; off) data=false ;; *) die "usage: motors on|off" ;; esac
  ros_env
  local out
  # The ros2 CLI can take 10-20 s to start on the busy Pi, more right after a boot.
  out=$(timeout 60 ros2 service call /motor_power std_srvs/srv/SetBool "{data: $data}" 2>&1 || true)
  if grep -q 'success=True' <<<"$out"; then
    info "motor power $1"
  else
    echo "!! /motor_power call failed: $(tail -n 2 <<<"$out" | tr '\n' ' ')"
  fi
}

cmd_start() {
  local motors=0
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --motors) motors=1; shift ;;
      --) shift; break ;;
      *) break ;;
    esac
  done
  if server_running || watchdog_running; then die "a session is already running; run 'stop' first"; fi
  ros_env
  port_open && die "port $PORT is already in use"
  local logdir extra=""
  logdir="$REPO/runs/$(date +%Y%m%d_%H%M%S)_robot_server"
  mkdir -p "$logdir"
  if [[ $# -gt 0 ]]; then extra=$(printf ' %q' "$@"); fi
  info "ROS_DOMAIN_ID=$ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-} RMW=$RMW_IMPLEMENTATION profile=${FASTRTPS_DEFAULT_PROFILES_FILE:-none}"
  info "starting robot server in tmux session '$SESSION', log: ${logdir#"$REPO"/}/server.log"
  tmux new-session -d -s "$SESSION" "bash '$REPO/scripts/robot/pi_session.sh' _serve '$logdir'$extra"
  for _ in $(seq 1 60); do
    port_open && break
    server_running || die "server exited; see ${logdir#"$REPO"/}/server.log"
    sleep 1
  done
  port_open || die "server did not open port $PORT within 60 s; see ${logdir#"$REPO"/}/server.log"
  info "listening on port $PORT"
  echo "$logdir" > "$STATE"

  local pid
  pid=$(server_pid)
  [[ -n "$pid" ]] || { cmd_stop; die "could not find the server process"; }
  info "starting watchdog for server pid $pid in tmux session '$WATCH_SESSION'"
  tmux new-session -d -s "$WATCH_SESSION" "bash '$REPO/scripts/robot/pi_session.sh' _watch '$logdir' $pid$extra"
  for _ in $(seq 1 60); do
    grep -q "watching robot server" "$logdir/watchdog.log" 2>/dev/null && break
    watchdog_running || break
    sleep 1
  done
  if ! grep -q "watching robot server" "$logdir/watchdog.log" 2>/dev/null; then
    echo "XX watchdog did not start (see ${logdir#"$REPO"/}/watchdog.log); stopping, not driving without it" >&2
    cmd_stop
    exit 1
  fi
  info "watchdog running"
  if [[ "$motors" == 1 ]]; then cmd_motors on; fi
}

cmd_watch() {
  # Runs inside the watchdog's tmux session.
  local logdir="$1" pid="$2"; shift 2
  ros_env
  exec > >(tee -ai "$logdir/watchdog.log") 2>&1
  export PYTHONPATH="$REPO:${PYTHONPATH:-}"
  exec python3 -m tb3_dreamer.robot_server.watchdog --pid "$pid" --config configs/robot_server/real.yaml "$@"
}

cmd_serve() {
  # Runs inside the tmux session. Ctrl-C reaches python, which stops the robot on the way out.
  local logdir="$1"; shift
  ros_env
  exec > >(tee -ai "$logdir/server.log") 2>&1
  bash "$REPO/scripts/run_robot_server.sh" real --logdir "$logdir" "$@"
}

cmd_stop() {
  local logdir=""
  if [[ -f "$STATE" ]]; then logdir=$(cat "$STATE"); fi
  if server_running; then
    info "stopping robot server"
    tmux send-keys -t "=$SESSION:" C-c
    for _ in $(seq 1 15); do server_running || break; sleep 1; done
    if server_running; then
      echo "!! server did not exit after Ctrl-C; closing its session"
      tmux kill-session -t "=$SESSION" || true
    fi
  else
    info "robot server is not running"
  fi
  # The watchdog sees the server exit, publishes zero velocity, switches the motors off and exits.
  if watchdog_running; then
    for _ in $(seq 1 20); do watchdog_running || break; sleep 1; done
    if watchdog_running; then
      echo "!! watchdog still running; closing its session"
      tmux kill-session -t "=$WATCH_SESSION" || true
    fi
  fi
  rm -f "$STATE"
  if [[ -n "$logdir" ]] && grep -q "motor power off: True" "$logdir/watchdog.log" 2>/dev/null; then
    info "watchdog published zero velocity and switched the motors off"
    return 0
  fi
  ros_env
  info "publishing zero velocity"
  timeout 60 ros2 topic pub --times 5 --rate 10 /cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null \
    || echo "!! zero-velocity publish failed"
  cmd_motors off
}

cmd_status() {
  if server_running; then echo "server: running (tmux session '$SESSION')"; else echo "server: not running"; fi
  if watchdog_running; then echo "watchdog: running"; else echo "watchdog: not running"; fi
  if port_open; then echo "port $PORT: listening"; else echo "port $PORT: closed"; fi
  ros_env
  timeout 30 python3 - <<'PY'
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

rclpy.init()
node = Node("daydreamer_status")
state = {}
try:
    from turtlebot3_msgs.msg import SensorState
    node.create_subscription(SensorState, "/sensor_state", lambda m: state.update(ss=m), qos_profile_sensor_data)
except ImportError:
    pass
t0 = time.time()
while time.time() - t0 < 3.0:
    rclpy.spin_once(node, timeout_sec=0.1)
pubs = sorted(f"{i.node_namespace.rstrip('/')}/{i.node_name}" for i in node.get_publishers_info_by_topic("/cmd_vel"))
print("/cmd_vel publishers:", ", ".join(pubs) or "none")
if "ss" in state:
    ss = state["ss"]
    print(f"motor torque: {'on' if ss.torque else 'off'}, OpenCR battery: {ss.battery:.2f} V")
    # A wheel motor reports its position even when still, so 0 and 0 means the motors are not answering the
    # board (2026-12-06: torque "on" but encoders 0/0 since boot, nothing moved; a power cycle fixed it).
    note = "  << both 0: the wheel motors are not answering; power-cycle the robot" if (ss.left_encoder, ss.right_encoder) == (0, 0) else ""
    print(f"wheel encoders: {ss.left_encoder} {ss.right_encoder}{note}")
else:
    print("no /sensor_state received")
node.destroy_node()
rclpy.shutdown()
PY
}

case "${1:-}" in
  start) shift; cmd_start "$@" ;;
  stop) cmd_stop ;;
  status) cmd_status ;;
  motors) shift; cmd_motors "$@" ;;
  attach) exec tmux attach -t "=$SESSION" ;;
  _serve) shift; cmd_serve "$@" ;;
  _watch) shift; cmd_watch "$@" ;;
  *) sed -n '2,10p' "$0"; exit 1 ;;
esac
