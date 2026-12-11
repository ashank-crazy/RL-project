#!/usr/bin/env bash
# Runs inside the tb3-dreamer-sim container, started by scripts/sim/podman_sim.sh (the image's entrypoint has
# already sourced ROS and the workspace). Starts a virtual display, headless Gazebo with the arena, and the
# robot server on ROS's own Python 3.10. If either exits, the other is stopped too.
set -uo pipefail
PORT="${1:-5556}"
cd /work
# Nothing in here needs the RL venv. Older images put it first on PATH, which makes ROS's
# `#!/usr/bin/env python3` scripts (spawn_entity.py) run on 3.11 and fail (no lxml, no rclpy).
export PATH="${PATH//\/opt\/venv\/bin:/}"
# Gazebo's own paths (stock models such as ground_plane and sun, its plugins). Without them the world loads
# with no ground and the robot falls forever: no lidar returns, no motion.
set +u   # Gazebo's setup.sh reads variables that may be unset
# shellcheck disable=SC1091
source /usr/share/gazebo/setup.sh
set -u
export GAZEBO_MODEL_PATH="/work/ros2_ws/src/tb3_rl_bringup/models:/opt/ros/humble/share/turtlebot3_gazebo/models:${GAZEBO_MODEL_PATH}"
# Gazebo Classic otherwise tries the old online model database at startup and stalls before loading the
# world, so /spawn_entity never appears. All models used here are installed locally.
export GAZEBO_MODEL_DATABASE_URI=""

# xvfb-run hangs waiting for Xvfb's ready signal in rootless containers, so start Xvfb directly.
# The waffle_pi camera sensor needs a display even with gui:=false.
Xvfb :99 -screen 0 1280x1024x24 -nolisten tcp >/dev/null 2>&1 &
export DISPLAY=:99
sleep 2

# arena.world runs at real time. arena_fast.world runs as fast as the CPU allows (~10x here); since the sim
# does not wait for the client, each 0.1 s step then lasts several sim-seconds (the robot overshoots).
ros2 launch tb3_rl_bringup sim_arena.launch.py gui:=false world:="${DD_SIM_WORLD:-arena.world}" &
LAUNCH=$!
# DD_SIM_OBSTACLES=configs/env/gazebo_course.yaml adds that config's task.obstacles to the world as boxes. First,
# so that the robot server (in real mode) takes its re-anchor reference scans with the boxes there, as on the floor.
if [[ -n "${DD_SIM_OBSTACLES:-}" ]]; then
  /usr/bin/python3 scripts/sim/spawn_obstacles.py "$DD_SIM_OBSTACLES" || echo "in_container: spawning the boxes failed"
fi
# DD_SIM_SERVER_CONFIG=configs/robot_server/real.yaml rehearses the real robot: drive-back resets, real limits.
/usr/bin/python3 -m tb3_dreamer.robot_server --config "${DD_SIM_SERVER_CONFIG:-configs/robot_server/gazebo.yaml}" \
  --port "$PORT" &
SERVER=$!

trap 'kill -INT $SERVER $LAUNCH 2>/dev/null' INT TERM
wait -n "$SERVER" "$LAUNCH"
echo "in_container: Gazebo or the robot server exited; stopping both"
kill -INT "$SERVER" "$LAUNCH" 2>/dev/null
wait
