#!/usr/bin/env python
"""Map of the obstacle course: where the robot can go without ending the episode, the demo goals and how a
demo (eval_only) run did on each of them.

    python scripts/plot_course.py --name course_map_asbuilt      # the current layout and demo goals, no run
    python scripts/plot_course.py --config configs/env/gazebo_course_demo.yaml --demo runs/<rehearsal> --name ...

The layout has changed over time (configs/env/course_layout.yaml), and a run must be drawn on the layout it ran
on: redraw an older map with that commit's configs (docs/results.md, "Rebuilding the figures").

An episode ends as a collision when the lidar sees anything closer than task.collision_dist (0.35 m) or the robot
leaves task.bounds. So the robot's centre can only be where it is at least that far from every box and inside the
bounds; the script flood-fills that free space from the start on a 1 cm grid. A goal is reachable when some
reachable point lies within task.goal_radius of it. The same check runs on goals drawn like the training sampler
draws them (task.goal.box, min_dist, obstacle_clearance), without and with the sampler's path check
(task.goal.require_path, on since 2026-11-28): the share of training goals that no policy can reach, before and
after. Pass --margin to try another clearance (the lidar sits 6.4 cm behind the centre, so 0.35 - 0.064 is the
most generous reading).

Writes <name>.png, <name>.pdf and <name>_summary.csv (one row per demo goal).
"""

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tb3_dreamer.config import load_config  # noqa: E402
from tb3_dreamer.env.reach import ReachMap, box_distance  # noqa: E402

TEXT, TEXT_2, GRID, SURFACE = "#0b0b0b", "#52514e", "#e4e3df", "#fcfcfb"
GOOD, CRITICAL, SERIOUS = "#0ca30c", "#d03b3b", "#ec835a"
BOX, KEEP_OUT, BLOCKED = "#8d8b85", "#e9e8e4", "#c9c7c0"


def reachable_set(bounds, boxes, margin, start, res=0.01):
    r = ReachMap(bounds, boxes, margin, start, res=res)
    if not r.start_free:
        raise SystemExit(f"the start {start} is inside the keep-out zone")
    return r


def sample_training_goals(task, n, rng, path_check):
    """Goals as tb3_dreamer/env/gym_env.py:_sample_goal draws them (the Gazebo bridge has no map: is_free = True),
    with or without its path check (task.goal.require_path, at task.goal.path_clearance)."""
    g, boxes = task["goal"], task.get("obstacles") or []
    start = task["start"]["pose"][:2]
    reach = ReachMap(task["bounds"], boxes, float(g.get("path_clearance", task["collision_dist"])), start)         if path_check else None
    out = []
    for _ in range(n):
        best = None
        for _ in range(200):
            x, y = rng.uniform(g["box"][0], g["box"][1]), rng.uniform(g["box"][2], g["box"][3])
            if box_distance(x, y, boxes) < float(g.get("obstacle_clearance", 0.0)):
                continue
            if reach is not None and not reach.reachable(x, y, float(task["goal_radius"])):
                continue
            best = (x, y)
            if math.hypot(x - start[0], y - start[1]) >= float(g.get("min_dist", 0.0)):
                break
        out.append(best)
    return np.array(out)


def tally(res):
    """(reached, failure kinds, steps of the successes) of one goal's [(outcome, steps), ...]."""
    return (sum(1 for kind, _ in res if kind == "reached"), sorted({kind for kind, _ in res if kind != "reached"}),
            [s for kind, s in res if kind == "reached"])


def describe(res):
    """Colour, marker and a short text for one goal's outcomes."""
    n_ok, kinds, steps = tally(res)
    counts = ", ".join(f"{kind} {sum(1 for k2, _ in res if k2 == kind)}/{len(res)}" for kind in kinds)
    if not res:
        return TEXT_2, "o", "not run"
    if n_ok == len(res):
        return GOOD, "o", f"reached {n_ok}/{len(res)}, {np.median(steps):.0f} steps"
    if n_ok == 0:
        return CRITICAL, "X", counts
    return SERIOUS, "o", f"reached {n_ok}/{len(res)}, " + counts


def demo_outcomes(run, sequence, max_steps, success_return):
    """Per demo goal: list of (outcome, steps). Episode i of an eval_only run with goal.sequence went to goal i % n."""
    rows = [json.loads(line) for line in open(Path(run) / "scores.jsonl")]
    prev, res = 0, [[] for _ in sequence]
    for i, r in enumerate(rows):
        length = int(r["step"] - prev) - 1   # DreamerV3 counts the reset observation as a step
        prev = r["step"]
        if r["episode/score"] > success_return:
            kind = "reached"
        elif length >= max_steps:
            kind = "timed out"
        else:
            kind = "collided"
        res[i % len(sequence)].append((kind, length))
    return res


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--config", default="configs/env/real_course_demo.yaml", help="env config with goal.sequence")
    p.add_argument("--goals", nargs="+", default=None, metavar="X,Y", help="demo goals instead of goal.sequence")
    p.add_argument("--demo", default="", help="eval_only run on --config's layout and goals, or ''")
    p.add_argument("--demo-label", default="Gazebo rehearsal")
    p.add_argument("--demo-short", default="mean action", help="its name on the per-goal lines with --compare")
    p.add_argument("--compare", default="",
                   help="a second eval_only run on the same goals, or ''")
    p.add_argument("--compare-short", default="sampled")
    p.add_argument("--margin", type=float, default=None, help="clearance from the boxes (default task.collision_dist)")
    p.add_argument("--samples", type=int, default=20000, help="training goals drawn for the unreachable share")
    p.add_argument("--success-return", type=float, default=5.0)
    p.add_argument("--name", default="course_map")
    p.add_argument("--out", default="docs/figures")
    a = p.parse_args()

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    task = load_config(a.config)["task"]
    boxes, bounds = task["obstacles"], task["bounds"]
    margin = float(task["collision_dist"]) if a.margin is None else a.margin
    radius = float(task["goal_radius"])
    start = task["start"]["pose"]
    seq = [[float(v) for v in g.split(",")] for g in a.goals] if a.goals else (task["goal"].get("sequence") or [])
    rmap = reachable_set(bounds, boxes, margin, start[:2])
    X, Y, free, seen = rmap.X, rmap.Y, rmap.free, rmap.seen

    share = {}   # share of training goals no policy can reach, without / with the sampler's path check
    for check in (False, True):
        goals = sample_training_goals(task, a.samples, np.random.default_rng(0), check)
        share[check] = 1.0 - np.mean([rmap.reachable(gx, gy, radius) for gx, gy in goals])

    outcomes = demo_outcomes(a.demo, seq, int(task["max_steps"]), a.success_return) \
        if a.demo and Path(a.demo, "scores.jsonl").exists() else None
    compare = demo_outcomes(a.compare, seq, int(task["max_steps"]), a.success_return) \
        if a.compare and Path(a.compare, "scores.jsonl").exists() else None
    step = 0.105 if compare is None else 0.125   # figure height per goal in the right margin

    matplotlib.rcParams["hatch.color"] = BLOCKED
    fig, ax = plt.subplots(figsize=(7.2, 5.7))
    fig.subplots_adjust(left=0.08, right=0.62, top=0.86, bottom=0.1)
    ext = [X[0, 0], X[0, -1], Y[0, 0], Y[-1, 0]]
    # keep-out (lidar would read < margin) in light grey, free but cut off from the start hatched
    ax.imshow(np.where(free, np.nan, 1.0), extent=ext, origin="lower", cmap=matplotlib.colors.ListedColormap([KEEP_OUT]),
              vmin=0, vmax=1, interpolation="nearest", zorder=0)
    cut_off = free & ~seen
    if cut_off.any():
        ax.contourf(X, Y, cut_off.astype(float), levels=[0.5, 1.5], colors="none", hatches=["////"], zorder=1)
        ax.contour(X, Y, cut_off.astype(float), levels=[0.5], colors=[BLOCKED], linewidths=1.0, zorder=1)
        iy, ix = np.nonzero(cut_off)
        ax.text(X[0, ix].max() - 0.02, Y[iy, 0].max() - 0.02, "walled off", fontsize=7.5, color=TEXT_2,
                ha="right", va="top", zorder=6, bbox=dict(facecolor=SURFACE, edgecolor="none", pad=1.5))
    for cx, cy, sx, sy in boxes:
        ax.add_patch(Rectangle((cx - sx / 2, cy - sy / 2), sx, sy, facecolor=BOX, edgecolor="none", zorder=3))
    ax.add_patch(Rectangle((bounds[0], bounds[2]), bounds[1] - bounds[0], bounds[3] - bounds[2], fill=False,
                           edgecolor=TEXT_2, linewidth=1.0, linestyle=(0, (4, 3)), zorder=4))
    ax.annotate("", xy=(start[0] + 0.16 * math.cos(start[2]), start[1] + 0.16 * math.sin(start[2])),
                xytext=(start[0], start[1]), arrowprops=dict(arrowstyle="-|>", color=TEXT, lw=1.5), zorder=5)
    ax.plot([start[0]], [start[1]], "o", color=TEXT, markersize=6, zorder=5)
    ax.text(start[0] - 0.04, start[1] - 0.06, "start", fontsize=8, color=TEXT, ha="right", va="top", zorder=6)

    rows = []
    for k, g in enumerate(seq):
        reach = rmap.reachable(g[0], g[1], radius)
        res = outcomes[k] if outcomes else []
        n_ok, kinds, steps = tally(res)
        color, marker, line = describe(res)
        if compare is not None:
            line = f"{a.demo_short}: {line}\n{a.compare_short}: {describe(compare[k])[2]}"
        ax.add_patch(plt.Circle(g, radius, facecolor="none", edgecolor=color, linewidth=1.0, linestyle=(0, (2, 2)),
                                zorder=5))
        ax.plot([g[0]], [g[1]], marker=marker, color=color, markersize=9, markeredgecolor=SURFACE,
                markeredgewidth=1.5, zorder=6)
        ax.text(g[0], g[1] + 0.035, str(k + 1), fontsize=8.5, color=TEXT, ha="center", va="bottom",
                fontweight="bold", zorder=7)
        row = [k + 1, g[0], g[1], "yes" if reach else "no", len(res), n_ok, " ".join(kinds),
               f"{np.median(steps):.0f}" if steps else ""]
        if compare is not None:
            c_ok, c_kinds, c_steps = tally(compare[k])
            row += [len(compare[k]), c_ok, " ".join(c_kinds), f"{np.median(c_steps):.0f}" if c_steps else ""]
        rows.append(row)
        # the per-goal line in the right margin
        y0 = 0.84 - step * k
        fig.text(0.65, y0, f"goal {k + 1}  ({g[0]:+.2f}, {g[1]:+.2f})", fontsize=8.5, color=TEXT, fontweight="bold",
                 va="top")
        fig.text(0.65, y0 - 0.032, ("reachable" if reach else "can't be reached: walled off") + "\n" + line,
                 fontsize=8.2, color=TEXT_2, va="top", linespacing=1.3)

    y_key = 0.84 - step * max(len(seq), 1) - 0.02
    for i, (patch, label) in enumerate([
            (dict(facecolor=BOX), "box, {:.0f} x {:.0f} cm".format(100 * max(boxes[0][2:]), 100 * min(boxes[0][2:]))),
            (dict(facecolor=KEEP_OUT), f"closer than {margin:.2f} m to a box:\nthe lidar would end the episode"),
            (dict(facecolor="none", hatch="////", edgecolor=BLOCKED), "free, but walled off by the\nboxes and the bounds"),
            (dict(facecolor="none", edgecolor=TEXT_2, linestyle=(0, (4, 3))), "bounds: leaving them ends the episode")]):
        yy = y_key - 0.075 * i
        fig.patches.append(Rectangle((0.65, yy - 0.022), 0.025, 0.03, transform=fig.transFigure, linewidth=1.0,
                                     **{"edgecolor": "none", **patch}))
        fig.text(0.69, yy - 0.007, label, fontsize=7.8, color=TEXT_2, va="center")

    ax.set_xlim(bounds[0] - 0.08, bounds[1] + 0.08)
    ax.set_ylim(bounds[2] - 0.08, bounds[3] + 0.08)
    ax.set_aspect("equal")
    ax.set_xlabel("x, m (the robot's forward direction at the start)", fontsize=9, color=TEXT_2)
    ax.set_ylabel("y, m (to the robot's left)", fontsize=9, color=TEXT_2)
    ax.tick_params(colors=TEXT_2, length=0, labelsize=8.5)
    for side in ax.spines.values():
        side.set_visible(False)

    title = "Obstacle course: where the robot can go, and the demo goals"
    walled = (f"{share[False]:.1%} of the goals the training sampler drew were walled off; it now skips them"
              + (f" ({share[True]:.1%} left)." if share[True] > 0 else ".")) if share[False] > 0 \
        else "Every goal the training sampler draws can be reached."
    sub = (walled + "\n"
           + (f"{a.demo_label}: {sum(len(r) for r in outcomes)} episodes, the {len(seq)} goals in turn"
              + (f"; colours: {a.demo_short}" if compare is not None else "") + "." if outcomes else ""))
    fig.text(0.012, 0.975, title, ha="left", va="top", fontsize=11.5, color=TEXT, fontweight="bold")
    fig.text(0.012, 0.935, sub, ha="left", va="top", fontsize=8.8, color=TEXT_2)

    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    for e in ("png", "pdf"):
        fig.savefig(out / f"{a.name}.{e}", dpi=200, facecolor="white")
    plt.close(fig)
    with open(out / f"{a.name}_summary.csv", "w", newline="") as f:
        w = csv.writer(f)
        head = ["goal", "x", "y", "reachable", "episodes", "reached", "failures", "median_steps_to_goal"]
        if compare is not None:
            head += [f"{a.compare_short}_{h}" for h in head[4:]]
        w.writerow(head)
        w.writerows(rows)
        w.writerow([])
        w.writerow(["training goals that can't be reached, no path check", f"{share[False]:.4f}",
                    f"margin {margin:.3f} m", f"{a.samples} draws"])
        w.writerow(["training goals that can't be reached, with path check", f"{share[True]:.4f}",
                    f"margin {margin:.3f} m", f"{a.samples} draws"])
    print("wrote", out / f"{a.name}.png", out / f"{a.name}.pdf", out / f"{a.name}_summary.csv")
    print(open(out / f"{a.name}_summary.csv").read())


if __name__ == "__main__":
    main()
