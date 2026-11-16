#!/usr/bin/env bash
# Start the robot server with the system Python inside a ROS 2 shell.
#
#   bash scripts/run_robot_server.sh gazebo          # Gazebo mode, port 5555
#   bash scripts/run_robot_server.sh real            # real robot
#   bash scripts/run_robot_server.sh real --set real.auto_reset.mode=manual
#
# Needs: a sourced ROS 2 install (ROS_DISTRO set) with python3-yaml and python3-numpy (standard).
set -euo pipefail
cd "$(dirname "$0")/.."
MODE="${1:-gazebo}"
shift || true

if [[ -z "${ROS_DISTRO:-}" ]]; then
  for d in humble jazzy iron; do
    if [[ -f "/opt/ros/$d/setup.bash" ]]; then
      # shellcheck disable=SC1090
      source "/opt/ros/$d/setup.bash"
      break
    fi
  done
fi
[[ -n "${ROS_DISTRO:-}" ]] || { echo "ROS 2 not found; source /opt/ros/<distro>/setup.bash first"; exit 1; }

export PYTHONPATH="$PWD:${PYTHONPATH:-}"
exec python3 -m tb3_dreamer.robot_server --config "configs/robot_server/${MODE}.yaml" "$@"
