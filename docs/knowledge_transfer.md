# Knowledge transfer: DayDreamer on TurtleBot3

Handover from Keerat to the team, written 2026-12-05. It covers what is on branch `robot/shared-pi-bringup`, what
is set up for the next robot session, what comes after it, and how to get the same access to the GPU box and the
robot.

**Read next, in this order:**
- [CLAUDE.md](../CLAUDE.md): design and rules.
- [README.md](../README.md): setup, mock and Gazebo.
- [docs/robot.md](robot.md): the robot runbook. The section to follow is "Obstacle course", then "Each session".
- [docs/results.md](results.md): every result, figure and archived run, and what each one means.

## 1. Where things are

| What | Where |
|---|---|
| Code | `github.com/ashank-crazy/RL-project`, branch `robot/shared-pi-bringup` at `17b73dd`. It is 44 commits ahead of `main`, which stops at the merge of PR #1 (the first env, mock sim, robot server, training code and Pi bring-up). |
| GPU box (`gpu2`) | `rl-group3@192.168.3.215`. Repo in `~/RL-project`, Python env in `.venv`, checkpoints in `~/RL-project/runs/` (not in git). Reachable from the campus network; when we were off it, the institute VPN worked. |
| Robot | TurtleBot3 Waffle Pi `wafflepi-anushk-03`, shared with another group. Log in as `ubuntu@192.168.0.174` (Wi-Fi) or `.173` (Ethernet), only from the team router. Our repo is `~/DayDreamer/RL-project`. |
| Robot password | `.env.robot` at the repo root (gitignored; template `.env.robot.example`). Ask Keerat for it. Never commit it, paste it into a chat, or give it to Claude. Use SSH keys (section 6). |
| Run data, figures | `docs/data/runs/<run>/` (scores, config, git hash, per-episode lists) and `docs/figures/` (PNG for slides, PDF for the report). |
| Robot videos | Not in git (`*.mp4` is ignored). Keep them in the team drive, named after the run they show. |

## 2. Brief history

| Date | What happened | Commits |
|---|---|---|
| Nov 25 | **Bring-up on the shared robot.** The robot server runs on the Pi (`scripts/robot/pi_session.sh`). A wheels-up test showed the drivers keep the last command forever, so we added a Pi-side watchdog. Gazebo now runs on gpu2 under rootless podman. A reverse SSH tunnel links gpu2 to the Pi. | f0eba9b..9a83800 |
| Nov 26 | **Gazebo matched to the real robot**, including lidar dropout. Overnight Dreamer pretraining: 368k steps, 97-99 % success. Fixed the SAC eval crash. **Seed sweep: Dreamer reaches 90 % success at 6.6k steps, SAC at 22.3k (3.4x fewer for Dreamer).** | c93a61d..56ddbf1 |
| Nov 27 | Starting from a checkpoint now works. Added a battery cutoff (11.0 V) and a stall check. **Real zero-shot: 4 of 5 goals**, but zigzagging. **Dreamer from scratch on the real robot: 50 % at first (odometry drift), then 97 % (71 of 73) with lidar re-anchoring.** Mean-action demo: 20 of 20 goals. This open-area run is the core DayDreamer result. Added the obstacle-course task and pretrained it in Gazebo (90 % at 34k). | 3c8995b..aec683f |
| Nov 28 | Goals no path reaches are skipped (`tb3_dreamer/env/reach.py`). Drive-back resets now stop within 3 cm. Gazebo course rehearsal: 17 of 18. | ae9e8bd..d3fa9ab |
| Dec 1 | **Real obstacle course.** Morning: zero-shot 3 of 4, fine-tune 85 % over the last 20, demo 8 of 10. The course was then rebuilt as measured. We added goal 5 straight behind box 1, routed drive-backs round the boxes, and demos that end on the start mark. Afternoon fine-tune: goal 5 6 of 9, goals 1, 2 and 4 9 of 11, goal 3 region 1 of 8. All 26 routed returns worked. | e88eede..32e8e84 |
| Dec 2 | **Gazebo prep for the next session**, see section 3. One finding: the afternoon model lost goal 3, even in Gazebo. | c527594..17b73dd |

**Against the project plan in CLAUDE.md:**
- **Done:**
  - one env for mock, Gazebo and real;
  - the Gazebo twin (arena and course);
  - the safety layer;
  - the TCP link and tunnel between learner and robot;
  - logging;
  - the SAC baseline (Gazebo);
  - Dreamer learning in Gazebo;
  - Dreamer learning from scratch on the real robot;
  - the stretch goal "pretrain in Gazebo, fine-tune on the robot" on the obstacle course, except goal 3.
- **Not done:**
  - ROBOTIS DQN baseline;
  - SAC on the real robot;
  - camera-only observations;
  - JetRacer;
  - external localization (odometry plus lidar re-anchoring is good enough so far).

## 3. Immediate next task: the next robot session

**Status after the 2026-12-06 session** (`docs/results.md`, section 4; branch `ashank/robot-session-2026-12-06`):
- **The demo is filmed:** goals 1, 2, 4 and 5, 8 of 8 (`20261206_course_demo4`).
- **Goal 3:** `course3` reached it 1 of 3 on the robot. The practice run below has not been done.
- **Robot fixes from that day** (`docs/robot.md`, "Problems seen on 2026-12-06"):
  - `pi_session.sh` gives our processes their own Fast DDS profile;
  - `status` shows the raw wheel encoders;
  - the battery cutoff is 11.3 V.
- **For the next demo video:** draw a 20 cm circle round each goal mark (`docs/figures/course_floor_marks.png`).
  The robot stops when its wheel axle enters that circle, not on the mark.

**Goal:**
1. Film a clean demo of the obstacle course.
2. Get goal 3 (back-left, past box 2) working on the robot.

Plan for two full batteries. The full procedure is `docs/robot.md`, "Obstacle course", "Each session".

### Already prepared (nothing to do)

**On gpu2** (last checked 2026-12-02):
- `~/RL-project` is at `17b73dd` on `robot/shared-pi-bringup`, with a clean tree.
- `.venv` works, the Gazebo sim is stopped, and no tmux sessions are left.
- These checkpoints are in `runs/`:

| Checkpoint | Use |
|---|---|
| `20261201_dreamer_course_finetune2` | **Demo model** for goals 1, 2, 4 and 5. It was fine-tuned on the real course on Dec 1 (6.3k real steps). |
| `20261201_dreamer_gazebo_course3` | **Start for goal 3.** Gazebo-trained, it reaches goal 3 4 of 4 on the current layout. |
| `20261126_dreamer_gazebo_pretrain`, `20261127_dreamer_real_scratch` | Open-area models: Gazebo pretraining, and the real from-scratch run. |

**In the repo** (`configs/env/`), each with a Gazebo twin `gazebo_course_*`:

| Config | What |
|---|---|
| `real_course_demo4.yaml` | Demo: goals 1, 2, 4, 5 in turn, back to the start in between. |
| `real_course_demo_goal3.yaml` | Goal 3 alone, to test a model on it. |
| `real_course_goal3.yaml` + `goal3_practice.yaml` | Fine-tune with 44 % of the goals at goal 3 and 22 % at goal 5. |
| `course_layout.yaml` | The course as built and measured (boxes, area, demo goals). |

**Rehearsed in Gazebo on Dec 2,** with the robot's own commands and drive-back resets:
- **The demo with `finetune2`:** goals 1, 2 and 4 6 of 6, ending 2.4 cm from the mark.
- **Goal 5 failed 2 of 2 in that rehearsal.** The route passes box 1's front-right corner at exactly the 0.35 m collision distance. On the robot it reached goal 5 in 6 of 9 tries (one was cut off by the end of the run), and both misses were at that corner. Treat goal 5 as the risky one; it is last in each round.
- **`finetune2` on goal 3:** 0 of 8. **`course3` on goal 3:** 4 of 4. The robot fine-tune unlearned goal 3. Its first 4.2k steps ran on the old layout, where going back-left meant a collision. So goal 3 is tested and practised from `course3`.
- **The practice run itself:** it trained, checkpointed and stopped itself at `--run.steps`.

**On the Pi:** the repo is at `0bea7f8`. The robot-server code has not changed since then (later commits touch only docs, trainer configs, scripts and tests), so it would run as it is. Sync it anyway (step 1 below).

### What is left: the session

**Before.**
- **Batteries:** charge two (about 12.4 V each). The battery drains about 0.5 V an hour even idle, and the cutoff is at 11.3 V (11.0 V until 2026-12-06). Swapping it reboots the Pi.
- **The course:** rebuild it if it was taken down, from `course_layout.yaml`:
  - two 35 x 13 x 25 cm boxes;
  - **box 1:** front face 0.49 m straight ahead, its 35 cm side facing the robot;
  - **box 2:** inner face 0.57 m to the left, running from 0.25 m behind to 0.10 m ahead;
  - the start mark, and the goals taped at (0, -0.75), (0.80, -0.60), (-0.70, 0.65), (-0.60, -0.60) and (1.10, 0), with x forward and y to the left of the start.
- **People:** someone stays at the OpenCR switch for every driving block.

**Steps** (laptop on the team router):
1. **Sync the Pi** from the laptop:
   `git push ssh://ubuntu@192.168.0.174/home/ubuntu/DayDreamer/RL-project robot/shared-pi-bringup:refs/remotes/origin/robot/shared-pi-bringup`,
   then on the Pi: `cd ~/DayDreamer/RL-project && git merge --ff-only origin/robot/shared-pi-bringup`.
2. **Place and check.**
   - Put the robot on the start mark: wheel axle on the cross, facing the middle of box 1.
   - On the Pi, start the server with the motors off: `bash scripts/robot/pi_session.sh start`.
   - From the laptop, check the placement: `python scripts/course_check.py --host 192.168.0.174`.
   - Both box faces should read within about 3 cm of the layout. If box 1 reads off to one side, the robot is turned. Fix it, then `pi_session.sh stop` and `start` again.
3. **Motors and tunnel.**
   - On the Pi: `bash scripts/robot/pi_session.sh motors on`.
   - On the laptop, kept open the whole time:
     `ssh -N -o ServerAliveInterval=15 -o ExitOnForwardFailure=yes -R 5555:192.168.0.174:5555 rl-group3@192.168.3.215`
4. **On gpu2, in tmux.**
   - Choose a free GPU with `nvidia-smi` (GPU 1 was free on Dec 2), then:
     ```bash
     cd ~/RL-project
     P="env TB3_REMOTE_HOST=127.0.0.1 CUDA_VISIBLE_DEVICES=1 .venv/bin/python scripts/train_dreamer.py --configs tb3 tb3_real_course --jax.prealloc False"
     ```
   - **Battery 1, the demo** (film it). Two rounds of goals 1, 2, 4 and 5, ending on the mark:
     ```bash
     $P --script eval_only --env.tb3.config configs/env/real_course_demo4.yaml --run.from_checkpoint runs/20261201_dreamer_course_finetune2 --run.policy_mean True --run.episodes 8 --run.home_at_end True --run.steps 1e5 --logdir runs/<date>_course_demo4
     ```
   - **Battery 2, goal 3.** Swap the battery first. The swap reboots the Pi, so redo steps 2 and 3: placement check, server, motors. The tunnel can stay open.
     1. **Test `course3` on goal 3**, no learning, about 5 min:
        ```bash
        $P --script eval_only --env.tb3.config configs/env/real_course_demo_goal3.yaml --run.from_checkpoint runs/20261201_dreamer_gazebo_course3 --run.policy_mean True --run.episodes 3 --run.home_at_end True --run.steps 1e5 --logdir runs/<date>_goal3_test_course3
        ```
     2. **Practice**, about one battery:
        ```bash
        $P --env.tb3.config configs/env/real_course_goal3.yaml --run.from_checkpoint runs/20261201_dreamer_gazebo_course3 --run.steps 6000 --logdir runs/<date>_dreamer_course_goal3
        ```
     3. **Check:** `.venv/bin/python scripts/analyse_episodes.py runs/<date>_dreamer_course_goal3` lists every goal-3 and goal-5 try.
        - If goal 3 worked in most of its last tries, run one round of all five goals with that model: the demo command with `real_course_demo.yaml`, `--run.episodes 5` and `--run.from_checkpoint runs/<date>_dreamer_course_goal3`.
        - Otherwise, goal 3 stays "works in simulation" in the report.
5. **Finish.**
   - If a run stopped mid-episode, bring the robot back to the mark from gpu2, on a route round the boxes:
     `TB3_REMOTE_HOST=127.0.0.1 .venv/bin/python scripts/go_home.py --env configs/env/real_course.yaml`.
     Pass `--env`: the default `real.yaml` knows no boxes and drives straight back.
   - Then `pi_session.sh stop` on the Pi, and close the tunnel (Ctrl-C).
   - On Windows, check that no `ssh.exe` tunnel is left: `Get-CimInstance Win32_Process -Filter "Name='ssh.exe'" | Select ProcessId, CommandLine`, then `Stop-Process -Id <id>`.
6. **Archive.** For each run, copy `scores.jsonl`, `config.yaml` and `git_hash.txt` from gpu2 into `docs/data/runs/<run>/`. For training runs, also add `analyse_episodes.py` output as `episodes.txt`. Add the rows to `docs/results.md` (section 4 and the table in section 5).

**Gotchas from earlier sessions:**
- **Motion needs a person.** Never switch the motors on or start a run unless someone is at the robot, the area is clear and they say go.
- **If the trainer stops with "robot not responding",** check the battery, then `pi_session.sh stop` and `start --motors`. Rerun the same command with the same `--logdir` to resume.
- **Tunnel drops:** the trainer reconnects if the tunnel is back within about 2 minutes. If the laptop drops off the team router (to 192.168.1.x), the session ends.
- **Keep people more than 0.5 m away.** Anyone closer counts as a collision for the robot.

## 4. Further tasks, after that session

1. **Report and final evaluation** (week 6).
   - `docs/results.md` already holds every number and figure, with notes on how to use them.
   - Collect and edit the videos.
2. **Goal 3:** a five-goal demo if the practice works; otherwise report it honestly. The analysis is in `docs/results.md` section 4.
3. **Optional "it adapts" demo:** move a box and keep training on the robot. This was planned on Nov 27 and never done.
4. **Optional baselines:** SAC on the real robot (the SAC code runs on the same env), and ROBOTIS DQN if time allows.
5. **Stretch:** camera-only observations, the JetRacer port, external localization.
6. **Merge into `main`:** open a PR from the working branch once the demo is final.

## 5. Working on a new branch

Fork from this branch rather than committing on it, so `robot/shared-pi-bringup` stays as the state of this
handover:

```bash
git fetch origin
git switch -c <your-branch> origin/robot/shared-pi-bringup
git push -u origin <your-branch>
```

**gpu2 and the Pi have no GitHub login,** so they cannot pull. Push to them from your laptop over SSH, then merge on the box:

```bash
# laptop
git push ssh://rl-group3@192.168.3.215/home/rl-group3/RL-project <your-branch>:refs/remotes/origin/<your-branch>
git push ssh://ubuntu@192.168.0.174/home/ubuntu/DayDreamer/RL-project <your-branch>:refs/remotes/origin/<your-branch>

# on the box, the first time (both have robot/shared-pi-bringup checked out; `git status` must be clean)
git switch -c <your-branch> origin/<your-branch>
# on the box, every time after that
git merge --ff-only origin/<your-branch>
```

`runs/` is gitignored, so switching branches never touches checkpoints or logs.

**Conventions:**
- Commit as yourself.
- Run `pytest -q` before pushing (tests use the mock only).
- Every run logs its config and git hash under `runs/`.
- All knobs live in `configs/`.
- The robot server stays Python 3.10 and uses only rclpy, numpy and pyyaml.

## 6. SSH keys: access without passwords (and for Claude Code)

Claude Code runs `ssh` in a shell that cannot type passwords. It worked here because the laptop logs in to gpu2 and
the Pi with an SSH key. Each of you sets this up once on your own laptop. **You** type each password once, in your
own terminal. Never give a password to Claude.

**1. Make a key** (skip if `~/.ssh/id_ed25519` exists). Press Enter at the passphrase prompt for no passphrase (see the note below):

```powershell
ssh-keygen -t ed25519 -C "<name>-laptop" -f "$env:USERPROFILE\.ssh\id_ed25519"
```
On macOS or Linux, use `ssh-keygen -t ed25519 -C "<name>-laptop" -f ~/.ssh/id_ed25519`.

**2. Copy the public key to gpu2.** It asks for the `rl-group3` password once:

```powershell
Get-Content "$env:USERPROFILE\.ssh\id_ed25519.pub" | ssh rl-group3@192.168.3.215 "mkdir -p ~/.ssh && chmod 700 ~/.ssh && cat >> ~/.ssh/authorized_keys && chmod 600 ~/.ssh/authorized_keys"
```
On macOS or Linux, use `ssh-copy-id rl-group3@192.168.3.215`.

**3. Copy it to the Pi,** from the team router. It asks for the Pi password from `.env.robot` once:

```powershell
Get-Content "$env:USERPROFILE\.ssh\id_ed25519.pub" | ssh ubuntu@192.168.0.174 "mkdir -p ~/.ssh && chmod 700 ~/.ssh && cat >> ~/.ssh/authorized_keys && chmod 600 ~/.ssh/authorized_keys"
```
This only appends a line. Never edit or remove the lines already there: some belong to the other group.

**4. Test.** Both must print without asking anything:

```powershell
ssh -o BatchMode=yes rl-group3@192.168.3.215 hostname
ssh -o BatchMode=yes ubuntu@192.168.0.174 hostname
```
Now Claude Code can run `ssh`, `scp` and the `git push ssh://...` syncs on its own, within the permissions you
allow it.

**About the passphrase:** with none, anyone who copies your `id_ed25519` file can log in to both machines. So keep
the laptop locked. The safer alternative is a passphrase plus the SSH agent, which Claude can use too. On Windows,
in an admin PowerShell, run `Set-Service ssh-agent -StartupType Automatic; Start-Service ssh-agent` once. Then run
`ssh-add` (it asks for the passphrase once per login).

**Rules for working on these machines, with or without Claude.** Keerat's Claude memory doesn't come with the
repo; `CLAUDE.md` does, and covers most of these:
- **Robot:**
  - Never change anything of the other group's: `/opt/eventmonitor`, `/etc/eventmonitor`, their systemd services and Docker, `~/.bashrc`, `~/turtlebot3_ws`, apt packages, the OpenCR firmware. Our code lives only in `~/DayDreamer/RL-project`.
  - No motion, and no `pi_session.sh motors on`, without a clear area and a person at the robot who says go.
- **gpu2:**
  - It is shared. Use one GPU with `--jax.prealloc False`.
  - Stop the Gazebo sim when idle (`bash scripts/sim/podman_sim.sh down`); it takes about 3 CPU cores.
  - Leave other groups' files alone, such as the `LLM_Tree_Search` folder in the home directory.
- **Tunnel:** open it only during robot sessions. While it is open, anyone on gpu2 can reach the robot's port.
