# Results

Everything we have measured so far, the figures for the report, and what each one means. Last updated 2026-11-28.

**Where things are.**
- Figures (PNG for slides, PDF for the report) and the numbers behind them (`*_summary.csv`) are in `docs/figures/`.
- The per-episode logs of every run reported here are in `docs/data/runs/<run>/`, one folder per run.
  - Dreamer runs: `scores.jsonl`, the end step and return of each episode.
  - SAC runs: `monitor.monitor.csv` and `eval.csv`.
  - Every run also has its `config.yaml` and `git_hash.txt`.
- Checkpoints and full logs are too big for git. They stay on the GPU box in `~/RL-project/runs/<same name>`.
- Videos of the robot are not in git (`*.mp4` is ignored). Keep them in the team drive, named after the run they show.

**Definitions used throughout.**
- **Step:** one 0.1 s velocity command. On the real robot a step takes about 0.12 s, because of the Wi-Fi round trip.
- **Steps to goal:** the number of actions in an episode that reached the goal.
- **Success:** the episode ended at the goal.
  - Dreamer's `scores.jsonl` stores only the return. So an episode counts as a success when its return is above 5: the goal gives +10 and a collision -10, so returns split cleanly.
  - On SAC's logs this rule agrees with the logged success flag on every episode.
- **Episode end:** the goal is reached (within 0.20 m), or a collision happens, or 300 steps pass. A collision is a lidar return under 0.35 m or leaving the area's bounds.

## Headline numbers

| What | Result | Figure / run |
|---|---|---|
| Gazebo, open area: steps to 90 % success | **Dreamer 6.6k, SAC 22.3k (3.4x fewer)**, mean of 3 seeds each | `gazebo_seeds_*` |
| Gazebo, open area: success once trained | Dreamer 97-100 %, SAC 97-100 % (after 20k steps) | `gazebo_seeds_summary.csv` |
| Real robot, Gazebo policy with no real training (zero-shot) | 4 of 5 goals; it zigzags and needs ~100 steps (~50 in Gazebo) | `20261127_real_zeroshot` |
| Real robot, Dreamer from scratch | 50 % over the first 10.1k steps (limited by odometry drift); then **97 % (71 of 73)** with lidar re-anchoring; 14.8k steps in all | `real_run2` |
| Real robot, the trained policy acting with its mean action | **20 of 20 goals** (2 more were blocked by a person on purpose); median 42 steps, against 68 while training | `real_run2` |
| Gazebo, obstacle course | 90 % at 34k steps (open area: 6.6k); 90.4 % over the last 50k steps, an estimated 97 % of the goals that can be reached | `gazebo_course`, `course_map` |
| Gazebo rehearsal of the course demo | goals 3 and 4 reached 7 of 7 times; goal 1 can't be reached at all; goal 2 collided 4 of 4 | `course_map` |

## 1. Gazebo, open area: Dreamer against SAC

![success rate](figures/gazebo_seeds_success.png)

**Figures.**
- `gazebo_seeds_success`: success over the last 50 episodes against environment steps. The line is the mean of the 3 seeds; the band spans them.
- `gazebo_seeds_steps`: the steps each seed needed to reach 50, 80 and 90 % success.
- `gazebo_seeds_return`: episode return.

**Runs:** `20261126_dreamer_gazebo_s{0,1,2}` and `20261126_sac_gazebo_s{0,1,2}`.

**Setup.** The same task as on the real robot:
- 1.4 m x 1.4 m area, goals within ±0.5 m and at least 0.45 m away;
- 36 lidar bins, with 30 % of beams dropped like the LDS-02 drops them;
- random start heading.

Dreamer used the DreamerV3 parallel script: acting and training run asynchronously, as in the paper, with a train ratio of 512. SAC (Stable-Baselines3) ran one gradient step per environment step, done in a batch at the end of each episode. Per-step updates on the shared GPU box stretched the 0.1 s control step to 0.16-0.20 s.

| Seed | Dreamer: 50 / 80 / 90 % at step | SAC: 50 / 80 / 90 % at step | Success after 20k: Dreamer / SAC |
|---|---|---|---|
| 0 | 4.8k / 6.0k / 6.4k | 16.4k / 18.3k / 18.7k | 98.9 % / 98.9 % |
| 1 | 5.5k / 6.3k / 6.6k | 16.5k / 19.1k / 20.0k | 97.2 % / 99.6 % |
| 2 | 5.7k / 6.5k / 6.8k | 17.3k / 23.0k / 28.3k | 99.6 % / 97.1 % |

**What it shows.** Both methods end up equally good, but Dreamer gets there 3.4 times faster in environment steps. That is the paper's central claim: a world model makes online learning sample-efficient enough for a real robot. 6.6k steps is about 11 minutes of driving.

**For the report.** This is the sim result and the model-free comparison: the paper also compares Dreamer with model-free baselines on its robots. Use `gazebo_seeds_success` as the main panel and `gazebo_seeds_steps` as the compact version for slides.

## 2. Real robot, open area

### Zero-shot transfer (`20261127_real_zeroshot`)
The open-area Gazebo model (`20261126_dreamer_gazebo_pretrain`: 368k steps, 98 % over its last 100 episodes) ran on the robot with no learning.
- **Result:** it reached 4 of 5 goals, but zigzagged the whole way and needed 75-125 steps (about 50 in Gazebo).
- **Why:** the real motors lag, and Gazebo's don't, so the policy over-corrects its heading.
- **The 6th episode:** the motor driver lost the motors on a sagging battery, so the robot couldn't move. That episode is a time-out, not a policy failure. The robot server now stops the session when this happens.

There is no figure; the numbers are enough for one sentence in the report. Its point is the sim-to-real gap: the Gazebo policy transfers, but poorly. Learning on the robot fixes that.

### Dreamer from scratch on the robot (`20261127_dreamer_real_scratch`)

![real run 2](figures/real_run2.png)

**Figure:** `real_run2`.
- **Top:** success over the last 20 episodes.
- **Bottom:** steps to goal of each successful episode (dots), with their rolling median.
- **Grey:** the same task in Gazebo, 3 seeds.
- **Vertical line:** where lidar re-anchoring was switched on (the run was resumed from its own checkpoint).
- **Diamonds:** the demo run of the trained policy, afterwards.

| Part | Steps | Episodes | Reached goal | Median steps to goal |
|---|---|---|---|---|
| Wheel odometry only | 0-10.1k | 113 | 50 % | 99 |
| With lidar re-anchoring | 10.1k-14.8k | 73 | 97 % (71) | 60 |
| Demo, mean action (`20261127_real_demo_mean`) | - | 22 | 20; the other 2 were a person stepping in front on purpose | 42 (mean 48) |

**What it shows.** Dreamer learns goal-reaching on the real TurtleBot3 from scratch, with no simulator in the loop: the DayDreamer result on our robot.

**Why the first part plateaued.** It levelled off at about 50 % because of the robot's position estimate, not because learning failed.
- After about 25 minutes of drive-back resets, wheel odometry had drifted: the robot's true start slid away from where it thought it was.
- The training area moved toward real objects, and collisions went from about 2 in 32 episodes to about 32 in the next 81.
- **The fix:** the robot server matches the lidar scan against reference scans taken at the start, and corrects the pose after every reset. It made 42 corrections of 1-3 cm and 1-3°, and rejected none.
- **The result:** with the same network, success went to 97 % and steps to goal fell from about 100 to 60.

**Cost on the robot.** 14.8k steps is about 30 minutes of commands. With resets and a battery change it was about 1 h 20 min on the floor.

**Testing the re-anchoring in Gazebo.** We added 5 cm, 3 cm and 2° of odometry error per reset:
- without re-anchoring, the true start was 25 cm off within 6 resets;
- with it, the error stayed within the reset's own 6 cm tolerance.

The server logs of this test are on the GPU box, in `runs/drifttest_{on,off}.log`.

**For the report.** This is the main figure. Tell it as two parts:
1. It learns.
2. Drift then became the limit; re-anchoring removed it.

Odometry drift is one of the known risks in our plan (CLAUDE.md, "Known risks") for long runs without external localization, so this is a finding, not a flaw.

### Demo mode: the mean action
**What we saw.** While learning, the robot zigzags: DreamerV3 samples every action from its policy, for exploration, and nothing penalises wiggling. `--run.policy_mean True` (eval only) acts with the mean action instead.

**Results:**
- **Gazebo** (`20261127_policymean_test_{mean,sampled}`): 21 of 21 goals in 53.6 steps on average, against 19 of 19 in 60.3 with sampling.
- **Real robot:** a median of 42 steps against 68 over the last 30 training episodes. The robot drives in straight lines.

**For the demo.** Show training with sampled actions; its zigzag is exploration, so say so. Show the finished policy with the mean action.

## 3. Obstacle course in Gazebo

### Learning the course (`20261127_dreamer_gazebo_course`)

![course learning](figures/gazebo_course.png)

**Figure:** `gazebo_course`. Same layout as `real_run2`, over 50 episodes.
- **Blue:** the course.
- **Grey:** the open-area seeds from section 1.

**The course.** Two 30 cm boxes stand in a 2 m x 2 m area, 0.6 m ahead of the start and 0.6 m to its left (`configs/env/course_layout.yaml`). The start heading is random.
- A controller that drives straight at the goal reaches only 50 %; the rest hit a box.
- **Dreamer** reached 50 % at 7.1k steps, 80 % at 13.2k and 90 % at 34.1k. Over the last 50k steps it reached 90.4 % (4.0 % time-outs, 5.6 % collisions), with a median of 95 steps to goal.
- **Steps to goal are not comparable with the open area:** these goals are farther away (up to ±0.8 m) and need detours.

**Most of the remaining failures are goals that can't be reached.**
- 6.8 % of the goals the training sampler draws are in a pocket that the boxes and the area's edges wall off (next section). No policy can reach those.
- If all of them failed, the policy reaches about 97 % of the goals that can be reached (90.4 / 93.2). This is an estimate: the logs don't record each episode's goal.

### Where the robot can go, and the demo rehearsal (`20261127_course_demo_rehearsal`)

![course map](figures/course_map.png)

**Figure:** `course_map`, a top view of the course, drawn by `scripts/plot_course.py`.
- **Light grey:** everywhere within 0.35 m of a box. The lidar would end the episode there.
- **Hatched:** free floor that the robot can't get to from the start without a collision.
- **Numbered goals:** the four demo goals of `configs/env/gazebo_course_demo.yaml`, coloured by how the rehearsal did on them.

**The rehearsal.** It ran like the real demo will:
- the course model with its mean action;
- the robot server in real mode, so the robot drives back to the start after each episode, with re-anchoring;
- the start heading fixed;
- 15 episodes, the four goals in turn.

Gazebo with the mean action is deterministic, so each goal got the same path every time.

| Goal | Can be reached | Rehearsal | Steps to goal |
|---|---|---|---|
| 1 (0.55, 0.60), between the boxes | **no** | timed out 3, collided 1 | - |
| 2 (0.80, -0.60), past box 1 on the right | yes | collided 4 of 4, at about step 55 | - |
| 3 (-0.60, 0.65), past box 2 on the left | yes | reached 4 of 4 | median 132 |
| 4 (-0.60, -0.60), open floor behind | yes | reached 3 of 3 | median 123 |

All 15 drive-back resets reached the start. Re-anchoring took its reference (537 lidar points) and found nothing to correct: Gazebo's odometry doesn't drift.

**Why goal 1 can't be reached.**
- **Between the boxes:** the gap between their corners is 0.42 m, but the lidar must stay 0.35 m from both, which needs 0.70 m.
- **Around either box:** going round leaves the ±1.0 m bounds.
- **Lidar offset:** the result holds even if we credit the lidar's 6.4 cm offset behind the robot's centre (`--margin 0.286`).
- **Where the plan went wrong:** it assumed the robot could go around one box, and the goal sampler only checks that goals are 0.4 m from the boxes, not that a path exists.

**Goal 2.** Goal 2 can be reached through the lane under box 1 (y ≤ -0.5). The straight line, though, passes 15 cm from the box's corner, and the policy cuts that corner.

**What it means for the demo.**
1. Goal 1 has to move.
2. Goal 2 needs work: fine-tuning on the course, or a test with sampled actions to see whether only the mean action fails there.
3. Goals 3 and 4 are ready. They show the detour around box 2 well: about 125-130 steps each, roughly 15 s on the robot.
4. The sampler should drop walled-off goals. That removes about 7 % of wasted episodes, which matters more on the robot than in Gazebo.

## 4. All archived runs

| Run (`docs/data/runs/`) | What | Episodes | Steps | Result | Code |
|---|---|---|---|---|---|
| `20261126_dreamer_gazebo_pretrain` | open area, overnight; the model for zero-shot | 6892 | 368k | 98 % over the last 100 | c93a61d |
| `20261126_dreamer_gazebo_s{0,1,2}` | open area, seed sweep | 454-530 | 31-34k | 90 % at 6.4-6.8k | fc5bc36 |
| `20261126_sac_gazebo_s{0,1,2}` | open area, seed sweep | 472-633 | 50k | 90 % at 18.7-28.3k | (monitor CSVs) |
| `20261127_rehearsal_zeroshot` | robot-day procedure in Gazebo: zero-shot | 15 | 0.8k | 15 of 15 | b6ededa |
| `20261127_rehearsal_finetune` | robot-day procedure in Gazebo: fine-tune | 42 | 2.0k | 42 of 42 | 8484138 |
| `20261127_real_zeroshot` | real robot, Gazebo policy | 6 | 0.7k | 4 of 5 (+1 dead motors) | 1f6537e |
| `20261127_dreamer_real_scratch` | real robot, from scratch (run 2) | 186 | 14.8k | 50 %, then 97 % | e9cedbb |
| `20261127_real_demo_mean` | real robot, demo with the mean action | 22 | 1.0k | 20 of 20 genuine | e9cedbb |
| `20261127_policymean_test_{mean,sampled}` | Gazebo, mean against sampled action | 21 / 19 | 1.1k each | all reached; 53.6 / 60.3 steps | 33c2cde |
| `20261127_dreamer_gazebo_course` | Gazebo obstacle course | 948 | 103k | 90 % at 34k | 2983ddb |
| `20261127_course_demo_rehearsal` | Gazebo course demo, mean action | 15 | 2.3k | goals 3, 4 yes; 1, 2 no | dcf9177 + random_yaw false |

## 5. Rebuilding the figures

From a fresh clone, with numpy and matplotlib (the `.venv` from `scripts/setup_gpu.sh` has both):

```bash
python scripts/plot_seed_sweep.py     # gazebo_seeds_{success,steps,return} + gazebo_seeds_summary.csv
python scripts/plot_real_run.py       # real_run2 + real_run2_summary.csv
python scripts/plot_course.py         # course_map + course_map_summary.csv
python scripts/plot_real_run.py --run docs/data/runs/20261127_dreamer_gazebo_course --run-label "Gazebo obstacle course" \
    --demo "" --sim "docs/data/runs/20261126_dreamer_gazebo_s*" --sim-label "Gazebo open area, no boxes" --window 50 \
    --xlabel "environment steps in Gazebo (thousands); 1 step = 0.1 s" --name gazebo_course \
    --title "Dreamer learns the obstacle course in Gazebo" --subtitle "..."   # gazebo_course
```

All of these default to the copies in `docs/data/runs/`. To add a new run:
1. Copy its `scores.jsonl` (or the SAC CSVs), `config.yaml` and `git_hash.txt` from the GPU box into `docs/data/runs/<run>/`.
2. Point the script at it with `--run`, `--demo` or `--sim`.
3. Add a row to the tables above.
