#!/usr/bin/env python
"""Plot a Gazebo seed sweep: Dreamer (scores.jsonl) against SAC (monitor.monitor.csv), several seeds each.

    python scripts/plot_seed_sweep.py            # the 2026-11-26 sweep (copies in docs/data/runs) -> docs/figures/gazebo_seeds_*
    python scripts/plot_seed_sweep.py --dreamer "runs/*_dreamer_gazebo_s*" --sac "runs/*_sac_gazebo_s*" --out figs

Writes, as PNG and PDF:
  gazebo_seeds_success   goal-reaching success rate against env steps (mean of the seeds, band = their range)
  gazebo_seeds_steps     env steps each seed needed to reach 50 / 80 / 90 % success
  gazebo_seeds_return    episode return against env steps
and gazebo_seeds_summary.csv with the numbers behind them.

Success per episode: SAC logs it. Dreamer's scores.jsonl has only the return, so an episode counts as a success
when its return is above --success-return (5): the goal bonus is +10 and a collision costs -10, so returns split
cleanly. On the SAC runs this rule agrees with the logged flag on every episode.
"""

import argparse
import csv
import glob
import json
from pathlib import Path

import numpy as np

DREAMER, SAC = "#2a78d6", "#eb6834"                 # categorical slots 1 and 2 (validated pair)
TEXT, TEXT_2, GRID = "#0b0b0b", "#52514e", "#e4e3df"
THRESHOLDS = (0.5, 0.8, 0.9)


def load_dreamer(run, success_return):
    rows = [json.loads(line) for line in open(Path(run) / "scores.jsonl")]
    step = np.array([r["step"] for r in rows], dtype=float)
    ret = np.array([r["episode/score"] for r in rows], dtype=float)
    return {"run": Path(run).name, "step": step, "ret": ret, "success": ret > success_return}


def load_sac(run, success_return):
    lines = open(Path(run) / "monitor.monitor.csv").read().splitlines()[1:]   # line 1 is a JSON header
    rows = list(csv.DictReader(lines))
    length = np.array([int(r["l"]) for r in rows], dtype=float)
    ret = np.array([float(r["r"]) for r in rows])
    success = np.array([r["success"] == "True" for r in rows])
    assert np.all(success == (ret > success_return)), "success rule disagrees with the logged flag"
    return {"run": Path(run).name, "step": np.cumsum(length), "ret": ret, "success": success}


def rolling(x, window):
    """Mean over the last `window` episodes (fewer at the start)."""
    c = np.cumsum(np.insert(np.asarray(x, dtype=float), 0, 0.0))
    i = np.arange(1, len(x) + 1)
    lo = np.maximum(0, i - window)
    return (c[i] - c[lo]) / (i - lo)


def first_crossing(run, thr, window):
    """First env step at which the success rate over a full window of episodes reaches `thr`."""
    r = rolling(run["success"], window)[window - 1:]
    hit = np.nonzero(r >= thr)[0]
    return float(run["step"][window - 1:][hit[0]]) if len(hit) else float("nan")


def on_grid(runs, key, window, grid):
    """Rolling `key` of each run on a common step grid; NaN outside a run's range."""
    out = []
    for run in runs:
        y = rolling(run[key], window)
        g = np.interp(grid, run["step"], y)
        g[(grid < run["step"][0]) | (grid > run["step"][-1])] = np.nan
        out.append(g)
    return np.array(out)


def style(ax):
    ax.grid(axis="y", color=GRID, linewidth=1.0, linestyle="-")
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(GRID)
    ax.tick_params(colors=TEXT_2, length=0, labelsize=9)
    ax.xaxis.label.set_color(TEXT_2)
    ax.yaxis.label.set_color(TEXT_2)


def title(fig, text, sub):
    fig.text(0.012, 0.975, text, ha="left", va="top", fontsize=11.5, color=TEXT, fontweight="semibold")
    fig.text(0.012, 0.915, sub, ha="left", va="top", fontsize=9, color=TEXT_2)


def curve_figure(plt, methods, key, window, ylabel, ytitle, sub, ylim, label_at, ref=None):
    """`label_at`: the y value at which each curve gets its name, beside where it first rises through it (the
    curves converge at the top, so names at the line ends would collide). The first curve is named on its right,
    in the gap between the curves; the others on their left."""
    fig, ax = plt.subplots(figsize=(7.0, 3.9))
    fig.subplots_adjust(left=0.09, right=0.97, top=0.80, bottom=0.14)
    top = max(r["step"][-1] for runs, _, _ in methods for r in runs)
    grid = np.arange(0.0, top + 1, 100.0)
    for k, (runs, name, color) in enumerate(methods):
        g = on_grid(runs, key, window, grid)
        ok = ~np.isnan(g).any(axis=0)                 # only where every seed has data
        y = g.mean(axis=0) * (100 if key == "success" else 1)
        lo = g.min(axis=0) * (100 if key == "success" else 1)
        hi = g.max(axis=0) * (100 if key == "success" else 1)
        x = grid / 1000
        ax.fill_between(x[ok], lo[ok], hi[ok], color=color, alpha=0.16, linewidth=0)
        ax.plot(x[ok], y[ok], color=color, linewidth=2, solid_capstyle="round", solid_joinstyle="round",
                label=f"{name} (mean of {len(runs)} seeds)")
        xs, ys = x[ok], y[ok]
        up = np.nonzero(ys >= label_at)[0]
        if len(up):
            right = k == 0
            ax.text(xs[up[0]] + (0.8 if right else -0.6), label_at, name, va="center",
                    ha="left" if right else "right", fontsize=9.5, color=TEXT, fontweight="bold")
    if ref is not None:
        ax.axhline(ref, color=TEXT_2, linewidth=0.8, linestyle="-", alpha=0.6, zorder=0)
        ax.text(0.3, ref + 1.2, f"{ref:.0f} %", fontsize=8.5, color=TEXT_2, va="bottom")
    ax.set_xlim(0, top / 1000)
    ax.set_ylim(*ylim)
    ax.set_xlabel("environment steps (thousands; 1 step = 0.1 s of driving)", fontsize=9)
    ax.set_ylabel(ylabel, fontsize=9)
    style(ax)
    ax.legend(loc="lower right", frameon=False, fontsize=8.5, labelcolor=TEXT, handlelength=1.6)
    title(fig, ytitle, sub)
    return fig


def steps_figure(plt, methods, window):
    fig, ax = plt.subplots(figsize=(7.0, 3.3))
    fig.subplots_adjust(left=0.20, right=0.97, top=0.76, bottom=0.17)
    rows = list(enumerate(THRESHOLDS))
    offset = {DREAMER: 0.16, SAC: -0.16}
    for runs, name, color in methods:
        for i, thr in rows:
            y = len(rows) - 1 - i
            v = np.array([first_crossing(r, thr, window) for r in runs]) / 1000
            yy = y + offset[color]
            ax.scatter(v, np.full_like(v, yy), s=56, color=color, edgecolors="white", linewidths=1.5, zorder=4,
                       label=name if i == 0 else None)
            m = np.nanmean(v)   # mean bar behind the dots but taller, so both stay visible when seeds agree
            ax.plot([m, m], [yy - 0.2, yy + 0.2], color=TEXT, linewidth=2, solid_capstyle="round", zorder=3)
            ax.text(np.nanmax(v) + 0.6, yy, f"mean {m:.1f}k", va="center", ha="left", fontsize=8.5, color=TEXT)
    ax.set_yticks([len(rows) - 1 - i for i, _ in rows])
    ax.set_yticklabels([f"{thr:.0%} success" for _, thr in rows], fontsize=9, color=TEXT)
    ax.set_ylim(-0.55, len(rows) - 0.45)
    right = max(first_crossing(r, max(THRESHOLDS), window) for runs, _, _ in methods for r in runs) / 1000
    ax.set_xlim(0, right * 1.22)   # room for the mean label after the last dot
    ax.set_xlabel(f"environment steps (thousands) until the {window}-episode success rate first reaches the level",
                  fontsize=9)
    style(ax)
    ax.grid(axis="x", color=GRID, linewidth=1.0)
    ax.grid(axis="y", visible=False)
    ax.legend(loc="upper right", frameon=False, fontsize=8.5, labelcolor=TEXT, handletextpad=0.3)
    title(fig, "Experience needed to learn the task",
          "One dot per seed; the black bar marks the mean. Lower is better.")
    return fig


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--dreamer", default="docs/data/runs/20261126_dreamer_gazebo_s*")
    p.add_argument("--sac", default="docs/data/runs/20261126_sac_gazebo_s*")
    p.add_argument("--out", default="docs/figures")
    p.add_argument("--window", type=int, default=50, help="episodes in the rolling average")
    p.add_argument("--success-return", type=float, default=5.0)
    a = p.parse_args()

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    dreamer = [load_dreamer(r, a.success_return) for r in sorted(glob.glob(a.dreamer)) if Path(r).is_dir()]
    sac = [load_sac(r, a.success_return) for r in sorted(glob.glob(a.sac)) if Path(r).is_dir()]
    if not dreamer or not sac:
        raise SystemExit(f"no runs found: dreamer {a.dreamer!r} ({len(dreamer)}), sac {a.sac!r} ({len(sac)})")
    methods = [(dreamer, "Dreamer", DREAMER), (sac, "SAC", SAC)]
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)

    figs = {
        "gazebo_seeds_success": curve_figure(
            plt, methods, "success", a.window, f"goal reached, % of the last {a.window} episodes",
            "Dreamer learns goal reaching with about 3x less experience than SAC",
            f"TurtleBot3 in Gazebo, {len(dreamer)} seeds each. Line: mean; band: range across seeds. "
            f"Dreamer runs end at ~{min(r['step'][-1] for r in dreamer) / 1000:.0f}k steps.",
            (0, 102), label_at=60, ref=90),
        "gazebo_seeds_steps": steps_figure(plt, methods, a.window),
        "gazebo_seeds_return": curve_figure(
            plt, methods, "ret", a.window, f"episode return, mean of the last {a.window} episodes",
            "Episode return", f"Goal +10, collision or leaving the area -10, plus progress. "
            f"{len(dreamer)} seeds each; band: range across seeds.", (-16, 13), label_at=2),
    }
    for name, fig in figs.items():
        for ext in ("png", "pdf"):
            fig.savefig(out / f"{name}.{ext}", dpi=200, facecolor="white")
        plt.close(fig)

    with open(out / "gazebo_seeds_summary.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["method", "run", "episodes", "env_steps"] + [f"steps_to_{t:.0%}" for t in THRESHOLDS]
                   + ["success_after_20k"])
        for runs, name, _ in methods:
            for r in runs:
                late = r["step"] > 20000
                w.writerow([name, r["run"], len(r["step"]), int(r["step"][-1])]
                           + [f"{first_crossing(r, t, a.window):.0f}" for t in THRESHOLDS]
                           + [f"{r['success'][late].mean():.4f}" if late.any() else ""])
    for runs, name, _ in methods:
        s = np.array([[first_crossing(r, t, a.window) for t in THRESHOLDS] for r in runs])
        print(f"{name}: steps to 50/80/90 %: " + ", ".join(
            f"{s[:, k].mean():.0f} +- {s[:, k].std(ddof=1) if len(runs) > 1 else 0:.0f}" for k in range(len(THRESHOLDS))))
    print("wrote", ", ".join(sorted(p.name for p in out.glob("gazebo_seeds_*"))))


if __name__ == "__main__":
    main()
