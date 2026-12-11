#!/usr/bin/env python
"""Plot one Dreamer run on the real robot: success and steps to goal while it learns, the Gazebo learning curve
for the same task as a reference, and an optional demo (eval_only) run of the trained policy.

    python scripts/plot_real_run.py            # run 2 of 2026-11-27 -> docs/figures/real_run2.{png,pdf}
    python scripts/plot_real_run.py --run runs/<real run> --demo runs/<eval run> --sim "runs/*_dreamer_gazebo_s*" \
        --mark 10100 "lidar re-anchoring on" --name real_run3 --title "..."

Any single Dreamer run works, e.g. a Gazebo run with --run-label, --sim-label and --xlabel (docs/results.md has
the command for the obstacle-course figure). The defaults read the copies in docs/data/runs/.

Success per episode is a return above --success-return (the goal bonus is +10, a collision -10), as in
scripts/plot_seed_sweep.py. A run resumed from its checkpoint restarts its step counter from the logger checkpoint,
a little before its last logged episode; where the step drops, later episodes are shifted so steps keep increasing
(the first resumed episode gets the median episode length).
"""

import argparse
import csv
import glob
import json
import warnings
from pathlib import Path

import numpy as np

REAL, SIM, DEMO = "#2a78d6", "#8d8b85", "#0b0b0b"
DATA = "docs/data/runs"   # copies of the runs' scores.jsonl, config.yaml and git hash (see docs/results.md)
TEXT, TEXT_2, GRID = "#0b0b0b", "#52514e", "#e4e3df"


def load(run, success_return):
    """(end step, episode length, success) per episode, with resume drops in the step counter removed."""
    rows = [json.loads(line) for line in open(Path(run) / "scores.jsonl")]
    raw = np.array([r["step"] for r in rows], dtype=float)
    ret = np.array([r["episode/score"] for r in rows], dtype=float)
    diffs = np.diff(np.concatenate([[0.0], raw]))
    ok = diffs > 0
    med = float(np.median(diffs[ok])) if ok.any() else 0.0
    length = np.where(ok, diffs, med)
    step = np.cumsum(length)
    resumes = [float(step[i - 1]) for i in np.nonzero(~ok)[0] if i > 0]
    # DreamerV3 counts the reset observation as a step: an episode of n actions spans n + 1 steps
    return {"step": step, "len": length - 1, "success": ret > success_return, "resumes": resumes}


def rolling(x, window):
    c = np.cumsum(np.insert(np.asarray(x, dtype=float), 0, 0.0))
    i = np.arange(1, len(x) + 1)
    lo = np.maximum(0, i - window)
    return (c[i] - c[lo]) / (i - lo)


def rolling_median(x, window):
    x = np.asarray(x, dtype=float)
    return np.array([np.median(x[max(0, i - window + 1):i + 1]) for i in range(len(x))])


def style(ax):
    ax.grid(axis="y", color=GRID, linewidth=1.0)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(GRID)
    ax.tick_params(colors=TEXT_2, length=0, labelsize=9)
    ax.xaxis.label.set_color(TEXT_2)
    ax.yaxis.label.set_color(TEXT_2)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--run", default=f"{DATA}/20261127_dreamer_real_scratch")
    p.add_argument("--run-label", default="real robot")
    p.add_argument("--demo", default=f"{DATA}/20261127_real_demo_mean",
                   help="eval_only run of the trained policy, or '' for none")
    p.add_argument("--demo-label", default="demo, mean action")
    p.add_argument("--demo-excluded", type=int, default=2,
                   help="demo failures not caused by the policy (2026-11-27: a person stepped in front on purpose)")
    p.add_argument("--sim", default=f"{DATA}/20261126_dreamer_gazebo_s*", help="Gazebo runs of the same task, or ''")
    p.add_argument("--sim-label", default="Gazebo, same task")
    p.add_argument("--xlabel", default="environment steps on the robot (thousands); "
                                       "1 step = 0.1 s command, ~0.12 s in practice")
    p.add_argument("--mark", nargs=2, metavar=("STEP", "LABEL"), default=None,
                   help="vertical marker; default: each resume, labelled 'lidar re-anchoring on'")
    p.add_argument("--mark-at", choices=("bottom", "top"), default="bottom", help="where the marker label goes")
    p.add_argument("--window", type=int, default=20, help="episodes in the rolling curves")
    p.add_argument("--success-return", type=float, default=5.0)
    p.add_argument("--name", default="real_run2")
    p.add_argument("--title", default="Dreamer learns goal reaching on the real TurtleBot3, from scratch")
    p.add_argument("--subtitle", default=None)
    p.add_argument("--out", default="docs/figures")
    a = p.parse_args()

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    warnings.filterwarnings("ignore", message="Mean of empty slice")   # grid points before any seed succeeded
    run = load(a.run, a.success_return)
    demo = load(a.demo, a.success_return) if a.demo and Path(a.demo, "scores.jsonl").exists() else None
    sims = [load(r, a.success_return) for r in sorted(glob.glob(a.sim)) if Path(r, "scores.jsonl").exists()]
    xmax = run["step"][-1] / 1000

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(7.2, 6.4), sharex=True, gridspec_kw={"height_ratios": [1, 1]})
    fig.subplots_adjust(left=0.1, right=0.78, top=0.86, bottom=0.09, hspace=0.12)
    w = a.window

    # --- top: success rate
    if sims:
        grid = np.arange(0, run["step"][-1] + 1, 100.0)
        curves = []
        for s in sims:
            y = np.interp(grid, s["step"], rolling(s["success"], w))
            y[grid > s["step"][-1]] = np.nan
            curves.append(y)
        ax1.plot(grid / 1000, 100 * np.nanmean(curves, axis=0), color=SIM, linewidth=1.5,
                 label=f"{a.sim_label} (mean of {len(sims)} seeds)")
    ax1.plot(run["step"] / 1000, 100 * rolling(run["success"], w), color=REAL, linewidth=2,
             solid_joinstyle="round", label=a.run_label)
    ax1.set_ylim(0, 104)
    ax1.set_ylabel(f"goal reached, % of last {w} episodes", fontsize=9)

    # --- bottom: steps to goal of the successful episodes
    s_ok = run["success"]
    ax2.scatter(run["step"][s_ok] / 1000, run["len"][s_ok], s=10, color=REAL, alpha=0.3, linewidths=0)
    ax2.plot(run["step"][s_ok] / 1000, rolling_median(run["len"][s_ok], w), color=REAL, linewidth=2,
             label=f"{a.run_label} (median of last {w} successes)")
    if sims:
        curves = []
        for s in sims:
            ok = s["success"]
            y = np.interp(grid, s["step"][ok], rolling_median(s["len"][ok], w))
            y[(grid > s["step"][-1]) | (grid < s["step"][ok][0])] = np.nan
            curves.append(y)
        ax2.plot(grid / 1000, np.nanmean(curves, axis=0), color=SIM, linewidth=1.5, label=a.sim_label)
    longest = float(run["len"][s_ok].max()) if s_ok.any() else 0.0
    ax2.set_ylim(0, 200 if longest <= 200 else 1.1 * longest)   # a goal behind a box can take 300+ steps
    ax2.set_ylabel("steps to reach the goal", fontsize=9)
    ax2.set_xlabel(a.xlabel, fontsize=9)

    marks = [(float(a.mark[0]), a.mark[1])] if a.mark else [(r, "lidar re-anchoring on") for r in run["resumes"]]
    for ax in (ax1, ax2):
        style(ax)
        ax.set_xlim(0, xmax)
        for x, label in marks:
            ax.axvline(x / 1000, color=TEXT_2, linewidth=0.8, alpha=0.7, zorder=0)
    y_mark, va = (100, "top") if a.mark_at == "top" else (4, "bottom")
    for i, (x, label) in enumerate(marks):
        ax1.text(x / 1000 + 0.15, y_mark, label + " →", ha="left", va=va, fontsize=8.5, color=TEXT_2)
        if i == 0 and not a.mark:
            ax1.text(x / 1000 - 0.15, y_mark, "← wheel odometry only", ha="right", va=va, fontsize=8.5,
                     color=TEXT_2)

    # demo results in the right margin, at the height they belong to
    if demo is not None:
        n, ok = len(demo["success"]), int(demo["success"].sum())
        n_eff = n - a.demo_excluded
        dl = demo["len"][demo["success"]]
        ax1.annotate(f"{a.demo_label}:\n{ok} of {n_eff} goals" + (f"\n(+{a.demo_excluded} blocked by\na person on purpose)"
                     if a.demo_excluded else ""), xy=(1.0, 100 * ok / max(n_eff, 1)), xycoords=("axes fraction", "data"),
                     xytext=(10, 0), textcoords="offset points", va="center", fontsize=8.5, color=TEXT)
        ax1.plot([xmax], [100 * ok / max(n_eff, 1)], marker="D", color=DEMO, markersize=6, clip_on=False, zorder=5)
        ax2.plot([xmax], [np.median(dl)], marker="D", color=DEMO, markersize=6, clip_on=False, zorder=5)
        ax2.annotate(f"{a.demo_label}:\nmedian {np.median(dl):.0f}, mean {dl.mean():.0f}", xy=(1.0, np.median(dl)),
                     xycoords=("axes fraction", "data"), xytext=(10, 0), textcoords="offset points", va="center",
                     fontsize=8.5, color=TEXT)
    ax1.legend(loc="lower right", bbox_to_anchor=(1.0, 0.1), frameon=False, fontsize=8, labelcolor=TEXT)
    ax2.legend(loc="upper right", frameon=False, fontsize=8, labelcolor=TEXT)

    n_ep = len(run["success"])
    sub = a.subtitle or (f"{n_ep} training episodes ({run['step'][-1] / 1000:.1f}k steps), learning online with no "
                         "simulator in the loop.\nGrey: the same task in Gazebo. Diamonds: the trained policy afterwards.")
    fig.text(0.012, 0.975, a.title, ha="left", va="top", fontsize=11.5, color=TEXT, fontweight="bold")
    fig.text(0.012, 0.935, sub, ha="left", va="top", fontsize=8.8, color=TEXT_2)

    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    for ext in ("png", "pdf"):
        fig.savefig(out / f"{a.name}.{ext}", dpi=200, facecolor="white")
    plt.close(fig)

    # numbers behind the figure, per segment between marks
    edges = [0.0] + [x for x, _ in marks] + [run["step"][-1] + 1]
    with open(out / f"{a.name}_summary.csv", "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["part", "from_step", "to_step", "episodes", "goal_rate", "median_steps_to_goal"])
        for i, (lo, hi) in enumerate(zip(edges[:-1], edges[1:])):
            m = (run["step"] > lo) & (run["step"] <= hi)
            ok = m & run["success"]
            wr.writerow([f"training {i + 1}", int(lo), int(min(hi, run["step"][-1])), int(m.sum()),
                         f"{run['success'][m].mean():.3f}", f"{np.median(run['len'][ok]):.0f}" if ok.any() else ""])
        if demo is not None:
            wr.writerow([a.demo_label, "", "", len(demo["success"]), f"{demo['success'].mean():.3f}",
                         f"{np.median(demo['len'][demo['success']]):.0f}"])
    print("wrote", out / f"{a.name}.png", out / f"{a.name}.pdf", out / f"{a.name}_summary.csv")
    print(open(out / f"{a.name}_summary.csv").read())


if __name__ == "__main__":
    main()
