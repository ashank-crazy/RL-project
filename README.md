# DayDreamer on TurtleBot3

Reproducing [DayDreamer: World Models for Physical Robot Learning](https://proceedings.mlr.press/v205/wu23c/wu23c.pdf)
(Wu et al., CoRL 2022) on a TurtleBot3 Waffle Pi: a Dreamer world model learns goal-reaching navigation
online, first in Gazebo and then from scratch on the real robot, with the learner running on a GPU and
the robot acting asynchronously.

RL course project, IIIT-Delhi, Monsoon 2026. Team: Ashank, Harsh, Keerat, Sanchay.
Design notes and conventions: [CLAUDE.md](CLAUDE.md). Real-robot checklist: [docs/robot.md](docs/robot.md).
Results so far, with the figures for the report and the data behind them: [docs/results.md](docs/results.md).
Handover for the team (where things stand, the next robot session, access): [docs/knowledge_transfer.md](docs/knowledge_transfer.md).

## How it fits together

```
 TurtleBot3 (ROS 2 drivers) <-- Wi-Fi --> robot server (ROS 2 node + TCP, system Python)
                                                 |  length-prefixed JSON, 10 Hz
                                     TurtleBot3NavEnv (Gymnasium, Python 3.11 venv)
                                        |                     |
                                 DreamerV3 (JAX)        SAC baseline (SB3)
```

* `tb3_dreamer/env/` – the environment. `core.py` holds the task (lidar bins, goal features, reward, termination),
  `mock.py` is a 2D kinematic stand-in with lidar raycasting, `remote.py` talks to the robot server.
  One Gym env, three backends, switched by config.
* `tb3_dreamer/robot_server/` – the ROS 2 side. Runs with the Python that ships with ROS 2. Owns `/cmd_vel`,
  the safety watchdog and episode resets (teleport in Gazebo, drive-back on the real robot).
* `tb3_dreamer/dreamer/train.py` – DreamerV3 entry point (`third_party/dreamerv3` submodule, untouched).
* `tb3_dreamer/agents/sac.py` – model-free baseline.
* `ros2_ws/src/tb3_rl_bringup/` – Gazebo arena (4 m x 4 m), goal marker, launch file.
* `configs/` – everything tunable. `env/*.yaml` per backend, `robot_server/*.yaml` per robot mode,
  `dreamer.yaml` config blocks, `sac.yaml`.

Observation: 36 lidar bins (min-pooled, normalised), goal `[distance, cos, sin]`, last command.
Action: `[v, w]` in `[-1, 1]` mapped to forward speed and yaw rate. Reward: progress toward the goal,
+10 at the goal, -10 on collision, small step cost. Details and knobs in `configs/env/mock.yaml`.

## Setup on the GPU machine

```bash
git clone --recurse-submodules git@github.com:ashank-crazy/RL-project.git
cd RL-project
bash scripts/setup_gpu.sh          # .venv with Python 3.11, SB3, JAX (CUDA 12); runs the tests
source .venv/bin/activate
```

No ROS needed for anything in this section. Check it works:

```bash
python scripts/smoke_test.py                                    # random + scripted policy on the mock
python scripts/train_sac.py --steps 100000                      # SAC baseline on the mock, ~10 min on GPU
python scripts/train_dreamer.py --configs tb3 tb3_mock --logdir runs/{timestamp}_dreamer_mock
python scripts/plot_runs.py runs/*_sac_mock runs/*_dreamer_mock -o curves.png
```

Every run lands in `runs/<timestamp>_<name>/` with its config and git hash. Dreamer writes `metrics.jsonl`
(and Scope summaries: `python -m scope.viewer --basedir runs --port 8000`), SAC writes `monitor.monitor.csv`
and `eval.csv`. Add `debug` to the Dreamer configs (`--configs tb3 tb3_mock debug`) for a tiny network that
runs the whole pipeline in a minute.

## Gazebo

Needs ROS 2 Humble + Gazebo Classic + `ros-humble-turtlebot3-gazebo`. Either natively on the GPU box or
with the Docker image (`docker/Dockerfile.sim`, GPU passthrough via `--gpus all`). Three terminals:

```bash
# 1. simulator (headless; drop gui:=false to watch it)
cd ros2_ws && colcon build --symlink-install && source install/setup.bash && cd ..
export TURTLEBOT3_MODEL=waffle_pi
ros2 launch tb3_rl_bringup sim_arena.launch.py gui:=false world:=arena.world

# 2. robot server (system python, ROS sourced)
bash scripts/run_robot_server.sh gazebo

# 3. trainer (venv)
python scripts/teleop_check.py                      # once: drives the sim robot, prints scan + pose
python scripts/train_dreamer.py --configs tb3 tb3_gazebo --logdir runs/{timestamp}_dreamer_gazebo
python scripts/train_sac.py --env configs/env/gazebo.yaml --name sac_gazebo
```

`tb3_gazebo` uses DreamerV3's `parallel` script: actor, learner, replay and the env run in separate
processes, so gradient steps never block the control loop. The same holds for `tb3_real`.
`docker/compose.yml` runs the three pieces as services.

Use `arena.world` (real time). The sim does not wait for the client, so in `arena_fast.world` each 0.1 s step
lasts several sim-seconds and the robot overshoots.

**Without Docker or ROS (the course GPU box), with rootless podman:**
```bash
podman build -f docker/Dockerfile.sim -t tb3-dreamer-sim .     # once, ~20 min
bash scripts/sim/podman_sim.sh up                               # Gazebo + robot server on port 5556
TB3_REMOTE_HOST=127.0.0.1 TB3_REMOTE_PORT=5556 .venv/bin/python scripts/teleop_check.py --port 5556
TB3_REMOTE_HOST=127.0.0.1 TB3_REMOTE_PORT=5556 CUDA_VISIBLE_DEVICES=0 .venv/bin/python scripts/train_dreamer.py \
  --configs tb3 tb3_gazebo --jax.prealloc False --logdir runs/{timestamp}_dreamer_gazebo
bash scripts/sim/podman_sim.sh down                             # when done: it uses ~3 CPU cores
```
Measured on the GPU box (2026-11-25): 8.7 env steps/s (115 ms per step), and the learner keeps up with the
train ratio.

Seed sweeps run one container per sweep and stop it at the end (`runs/<date>_<method>_gazebo_s<seed>/`):
```bash
tmux new -d -s dd-sweep-dreamer "CUDA_VISIBLE_DEVICES=0 bash scripts/sim/seed_sweep.sh dreamer 30000 0 1 2"
tmux new -d -s dd-sweep-sac "DD_SIM_NAME=dd-sim2 DD_SIM_PORT=5557 DD_SIM_DOMAIN=48 CUDA_VISIBLE_DEVICES= \
  bash scripts/sim/seed_sweep.sh sac 50000 0 1 2"
python scripts/plot_seed_sweep.py --dreamer "runs/*_dreamer_gazebo_s*" --sac "runs/*_sac_gazebo_s*"   # figures
```
SAC runs on the CPU there (`CUDA_VISIBLE_DEVICES=`): with the GPUs busy with other jobs, an action took 12 ms
and an update 36 ms on the GPU, against 0.2 ms and 12 ms on 4 CPU threads.

Result of the 2026-11-26 sweep (3 seeds each, `docs/figures/gazebo_seeds_*`): Dreamer first reaches 90 % success
(50-episode window) after 6.6k ± 0.2k env steps, SAC after 22.3k ± 5.2k (2.9-4.2x per seed); both then stay
at ~98.5 %.

## Real robot

See [docs/robot.md](docs/robot.md). Short version: bring up the robot, run
`bash scripts/run_robot_server.sh real` on the robot (or the lab PC), point `remote.host` in
`configs/env/real.yaml` at it, `python scripts/teleop_check.py --host <ip> --no-reset`, then
`python scripts/train_dreamer.py --configs tb3 tb3_real --logdir runs/{timestamp}_dreamer_real`.

Test `mode: real` of the robot server against Gazebo first: it exercises the drive-back auto-reset without
risking hardware.

## Development

```bash
pytest -q                           # mock backend only, ~2 s
python scripts/smoke_test.py --set mock.obstacles='[[0.8,0.8,0.5,0.5]]'
```

Rules of the road are in [CLAUDE.md](CLAUDE.md): one env interface for sim and real, hyperparameters in
configs, every run logs config + git hash, robot-commanding code is tested in Gazebo first, the safety stop
stays on, and the robot server stays Python-3.10-compatible with no RL dependencies.
