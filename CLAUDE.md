# DayDreamer on TurtleBot3 — RL Course Project

## Project
Reinforcement Learning course project, IIIT-Delhi, Monsoon 2026 (instructor: Prof. Sanjit Kaul).
Team: Ashank Deepak Kumar (2023150), Harsh Sharma (2023233), Keerat Singh (2023282), Sanchay Singh (2023478).

Paper: Wu, Escontrela, Hafner, Abbeel, Goldberg. "DayDreamer: World Models for Physical Robot Learning." CoRL 2022, PMLR 205:2226–2240.
PDF: https://proceedings.mlr.press/v205/wu23c/wu23c.pdf

Goal: reproduce DayDreamer-style online learning on a real TurtleBot3. The robot learns goal-reaching navigation from scratch in a few hours, with no simulator in the loop during real training.

## Method (what we are implementing)
- Dreamer world-model RL: an RSSM world model learns latent dynamics and reward from replayed real experience.
- The actor-critic is trained only on imagined latent rollouts (horizon ~15). The critic regresses λ-returns (λ = 0.95), and the actor maximises λ-returns plus an entropy bonus.
- Learner and actor run asynchronously. The robot keeps acting with the latest policy while the GPU learner trains from the replay buffer in parallel. Training must never block the control loop.

## Architecture (decided)
Two processes joined by a small TCP protocol (`tb3_dreamer/wire.py`), so the ROS side and the RL side never share a Python interpreter:

```
 robot (RPi, ROS 2 drivers)  <-ROS 2 / Wi-Fi->  robot server (ROS 2, system Python 3.10)
                                                        ^
                                                        | TCP, length-prefixed JSON, 10 Hz
                                                        v
                                   learner + actor (Python 3.11 venv, JAX, GPU)
```

- `tb3_dreamer/robot_server/`: ROS 2 node + TCP server. Subscribes `/scan`, `/odom` (or an external pose topic), publishes `/cmd_vel`, owns the safety watchdog and the episode reset (Gazebo teleport, or drive-back-to-start on the real robot). Runs with the system Python that ships with ROS 2 (Humble = 3.10). No RL dependencies.
- `tb3_dreamer/env/`: the RL-side environment. `core.py` is pure task logic (lidar binning, goal features, reward, termination), `mock.py` is a 2D kinematic stand-in with lidar raycasting, `remote.py` talks to the robot server. `gym_env.py` exposes all backends as one Gymnasium env, `embodied_env.py` adapts it for DreamerV3.
- Why: ROS 2 Humble is pinned to Python 3.10, DreamerV3 needs 3.11+. The TCP link is also the learner↔robot Wi-Fi link the paper's setup needs, so there is one mechanism for sim and real.
- Backbone: **DreamerV3** (`third_party/dreamerv3`, JAX). The official DayDreamer code (`third_party/daydreamer`, TF2, 2022) is kept for reference only.
- Backends are selected by a single flag: `backend: mock | remote` in `configs/env/*.yaml`, and the robot server runs in `mode: gazebo | real`.

## Upstream code we build on
- danijar/dreamerv3 (submodule): JAX, maintained. `--script parallel` gives separate actor/learner/replay processes, which is how we keep the control loop unblocked.
- danijar/daydreamer (submodule): official code, reference for the real-robot env patterns (A1/UR5/XArm). The Sphero navigation env is NOT released.
- ROBOTIS-GIT/turtlebot3_simulations: Gazebo worlds and robot models (installed via apt as `ros-humble-turtlebot3-gazebo`).
- ROBOTIS-GIT/turtlebot3_machine_learning: official DQN navigation env, reference for the Gazebo reset services.

## What we build
1. Gym-style env for TurtleBot3, one interface for mock / Gazebo / real:
   - obs: `lidar` (all beams min-pooled into N bins, normalised; 360 beams in Gazebo; on the lab robot's LDS-02 the count varies per scan, about 220–244), `goal` (distance, cos/sin of heading error), `vel` (last command)
   - action: continuous (2,) in [-1, 1] → linear velocity in [v_min, v_max], angular velocity in [-w_max, w_max]
   - reward: progress toward goal (shaped), optional negative distance, step penalty, goal bonus, collision penalty
   - episode end: goal reached, collision, or step limit
2. Gazebo twin of the lab arena (`ros2_ws/src/tb3_rl_bringup`, 4 m × 4 m fenced area + goal marker).
3. Safety layer: lidar-based stop on both sides of the link, a cmd_vel watchdog in the server, a separate Pi-side watchdog process that stops the robot if the server dies (the TurtleBot3 drivers keep the last command forever), auto-reset between episodes.
4. Learner (GPU) ↔ robot link over TCP.
5. Logging: every run writes config + git hash under `runs/<date>_<name>/`; Dreamer writes `metrics.jsonl`, SAC writes `monitor.csv`.
6. Baselines: SAC (Stable-Baselines3) on the same env; ROBOTIS DQN if time allows.

## Plan
- Wk 1: env + mock sim + Dreamer/SAC smoke tests (done on the mock); Gazebo arena.
- Wk 2–3: Dreamer learns goal-reaching in Gazebo; compare against SAC.
- Wk 4–5: real robot: robot server on the lab network, auto-reset, train from scratch.
- Wk 6: evaluation, plots, videos.
- Stretch: pre-train in Gazebo then fine-tune on the real robot (the paper's stated future work); camera-only obs; port to JetRacer.

## Hardware and access
- Robot: TurtleBot3 Waffle Pi `wafflepi-anushk-03`, RPi4 4 GB, LDS-02 lidar. It is **shared** with another group, whose EventMonitor services run its drivers. NEVER change anything of theirs (services, Docker, `/etc`, `/opt`, `~/.bashrc`, `~/turtlebot3_ws`, OpenCR firmware). Our code lives in `~/DayDreamer/RL-project`, and sessions run through `scripts/robot/pi_session.sh`. Details are in `docs/robot.md`. Login details live in `.env.robot` (gitignored). NEVER commit them.
- GPUs: an A100 and an RTX 3090, remote access only. Ashank clones this repo there and runs; nobody develops on the GPU box directly.
- Course GPU box: `rl-group3@192.168.3.215` (`gpu2`, 2× H100 NVL, Ubuntu 24.04, shared with other groups). The repo is in `~/RL-project` with `.venv` from `scripts/setup_gpu.sh`. It has no GitHub login, so push to it over SSH. There is no Docker or ROS for this account, but rootless podman runs Gazebo: `scripts/sim/podman_sim.sh up|status|down` (robot server on port 5556; trainer with `TB3_REMOTE_HOST=127.0.0.1 TB3_REMOTE_PORT=5556`). Stop it when idle, since it uses about 3 CPU cores on a shared box. The trainer reaches the robot through a reverse SSH tunnel opened from the laptop on the team router (`docs/robot.md`, "Training from the GPU box").
- Dev machines: an Apple M2 Mac and a Windows 11 laptop (neither has ROS). Only the mock backend and CPU tests run on them.
- ROS 2 distro: Humble on Ubuntu Server 22.04 (64-bit). On the shared robot, ROS stays on the Pi (`ROS_DOMAIN_ID=30`, `ROS_LOCALHOST_ONLY=1`, CycloneDDS, all set by their services). So the robot server runs on the Pi, and the trainer reaches it over TCP. `scripts/robot/setup_sbc_humble.sh` is only for an SD card of our own (fallback, see `docs/robot.md`).
- Localization on the real robot: TODO. Default is odometry; `topics.pose` in `configs/robot_server/real.yaml` can point at `/amcl_pose` or any external tracker.

## Conventions
- Keep sim and real envs behind ONE interface. The only difference is a config flag.
- All hyperparameters live in `configs/`, not hard-coded.
- Every run logs its config + git hash under `runs/<date>_<name>/`.
- Test anything that commands the real robot in Gazebo first (`mode: real` in the robot server also works against Gazebo, use it to test auto-reset). Never disable the safety stop.
- The robot server must stay dependency-light (rclpy, numpy, pyyaml only). It runs on the system Python.
- Python 3.10 syntax only inside `tb3_dreamer/robot_server/` and `tb3_dreamer/wire.py`.
- Run `pytest -q` before pushing. Tests use the mock backend only.

## Known risks
- Wi-Fi latency or drops between learner and robot (server stops the robot if commands stop arriving).
- Odometry drift over multi-hour runs without external localization.
- Reliable auto-reset on the real robot.
- Battery life during multi-hour training runs.
