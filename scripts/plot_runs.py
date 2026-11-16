#!/usr/bin/env python
"""Plot learning curves from one or more run directories (Dreamer metrics.jsonl and/or SAC monitor.csv).

    python scripts/plot_runs.py runs/2026*_dreamer_mock runs/2026*_sac_mock -o curves.png
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


def load_dreamer(logdir):
    path = Path(logdir) / "metrics.jsonl"
    if not path.exists():
        return None
    steps, scores, lengths = [], [], []
    for line in path.read_text().splitlines():
        try:
            row = json.loads(line)
        except json.JSONDecodeError:
            continue
        if "episode/score" in row:
            steps.append(row.get("step", 0))
            scores.append(row["episode/score"])
            lengths.append(row.get("episode/length", np.nan))
    return np.array(steps), np.array(scores)


def load_sac(logdir):
    import pandas as pd

    files = sorted(Path(logdir).glob("monitor*.csv"))
    if not files:
        return None
    frames = [pd.read_csv(f, skiprows=1) for f in files]
    df = pd.concat(frames, ignore_index=True)
    steps = np.cumsum(df["l"].values)
    return steps, df["r"].values


def smooth(y, k=20):
    if len(y) < k:
        return y
    return np.convolve(y, np.ones(k) / k, mode="valid")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("runs", nargs="+")
    p.add_argument("-o", "--out", default="curves.png")
    p.add_argument("--smooth", type=int, default=20)
    a = p.parse_args()

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(8, 4.5))
    for run in a.runs:
        data = load_dreamer(run) or load_sac(run)
        if data is None:
            print("no metrics found in", run)
            continue
        steps, scores = data
        ys = smooth(scores, a.smooth)
        xs = steps[len(steps) - len(ys):]
        ax.plot(xs, ys, label=Path(run).name)
    ax.set_xlabel("environment steps")
    ax.set_ylabel(f"episode return (moving avg {a.smooth})")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(a.out, dpi=150)
    print("wrote", a.out)


if __name__ == "__main__":
    main()
