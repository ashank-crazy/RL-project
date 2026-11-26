#!/usr/bin/env bash
# Seed sweep on the GPU box: start one Gazebo container, train one run per seed against it one after another,
# then stop the container (also on Ctrl-C or a crash). Run each sweep in tmux, one container per sweep:
#
#   tmux new -d -s dd-sweep-dreamer "bash scripts/sim/seed_sweep.sh dreamer 30000 0 1 2"
#   tmux new -d -s dd-sweep-sac "DD_SIM_NAME=dd-sim2 DD_SIM_PORT=5557 DD_SIM_DOMAIN=48 \
#     bash scripts/sim/seed_sweep.sh sac 50000 0 1 2"
#
# Each run writes runs/<date>_<method>_gazebo_s<seed>/ and a .log next to it. A logdir that already exists is
# skipped: Dreamer would resume it and SAC would overwrite it. Set CUDA_VISIBLE_DEVICES to pick the GPU.
set -uo pipefail
cd "$(dirname "$0")/../.."
[ $# -ge 3 ] || { echo "usage: $0 dreamer|sac STEPS SEED..." >&2; exit 2; }
METHOD="$1"; STEPS="$2"; shift 2
case "$METHOD" in dreamer|sac) ;; *) echo "unknown method: $METHOD" >&2; exit 2 ;; esac
export DD_SIM_PORT="${DD_SIM_PORT:-5556}"
DATE="${DD_SWEEP_DATE:-$(date +%Y%m%d)}"

trap 'bash scripts/sim/podman_sim.sh down' EXIT
bash scripts/sim/podman_sim.sh up || exit 1
export TB3_REMOTE_HOST=127.0.0.1 TB3_REMOTE_PORT="$DD_SIM_PORT" PYTHONUNBUFFERED=1

for SEED in "$@"; do
  RUN="runs/${DATE}_${METHOD}_gazebo_s${SEED}"
  if [ -e "$RUN" ]; then echo "==> $RUN exists, skipping"; continue; fi
  echo "==> $(date '+%F %T') $METHOD seed $SEED, $STEPS steps -> $RUN"
  if [ "$METHOD" = dreamer ]; then
    # stops itself at run.steps, after the next checkpoint (exit code 130, like Ctrl-C)
    .venv/bin/python scripts/train_dreamer.py --configs tb3 tb3_gazebo --jax.prealloc False \
      --seed "$SEED" --run.steps "$STEPS" --logdir "$RUN" > "$RUN.log" 2>&1
  else
    # torch defaults to one CPU thread per core (64 here), which thrashes on the shared, oversubscribed box
    OMP_NUM_THREADS="${OMP_NUM_THREADS:-4}" .venv/bin/python scripts/train_sac.py --env configs/env/gazebo.yaml \
      --steps "$STEPS" --seed "$SEED" --logdir "$RUN" > "$RUN.log" 2>&1
  fi
  echo "==> $(date '+%F %T') $METHOD seed $SEED exited with code $?"
done
