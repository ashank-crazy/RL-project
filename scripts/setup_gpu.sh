#!/usr/bin/env bash
# One-time setup of the RL side on a Linux box with an NVIDIA driver (CUDA 12).
# Creates .venv (Python 3.11), installs the package + SAC + DreamerV3 deps, runs the tests.
#
#   bash scripts/setup_gpu.sh            # GPU (jax[cuda12])
#   bash scripts/setup_gpu.sh --cpu      # CPU-only JAX (laptops, CI)
#
# The ROS side (robot server) does NOT use this venv; see scripts/run_robot_server.sh.
set -euo pipefail
cd "$(dirname "$0")/.."

REQ=requirements-dreamer-gpu.txt
[[ "${1:-}" == "--cpu" ]] && REQ=requirements-dreamer-cpu.txt

git submodule update --init --recursive

if command -v uv >/dev/null 2>&1; then
  uv venv --python 3.11 .venv
  PIP="uv pip install --python .venv/bin/python"
else
  PY=$(command -v python3.11 || true)
  if [[ -z "$PY" ]]; then
    echo "Need python3.11 (or install uv: https://docs.astral.sh/uv/). On Ubuntu 22.04:"
    echo "  sudo add-apt-repository ppa:deadsnakes/ppa && sudo apt install python3.11 python3.11-venv"
    exit 1
  fi
  "$PY" -m venv .venv
  .venv/bin/pip install -U pip
  PIP=".venv/bin/pip install"
fi

$PIP -e ".[sb3,dev]"
$PIP -r "$REQ"

echo
.venv/bin/python -c "import jax; print('JAX backend:', jax.default_backend(), jax.devices())"
.venv/bin/python -m pytest -q tests
echo
echo "Done. Activate with:  source .venv/bin/activate"
