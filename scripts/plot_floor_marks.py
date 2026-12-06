#!/usr/bin/env python
"""Draw where to mark the obstacle course on the floor: start cross, boxes and goal circles, to scale, in cm.

    python scripts/plot_floor_marks.py                      # -> docs/figures/course_floor_marks.png

Top view as seen from behind the robot at the start (it faces up the page; its right is the page's right).
Every number comes from the configs: boxes and bounds from configs/env/course_layout.yaml, the goals and their
order from the demo config, the goal radius from its task config. A goal counts as reached when the middle of
the robot's wheel axle is within goal_radius of it, so each goal is drawn as a + with a circle of that radius.
"""

import argparse
import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, Rectangle  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tb3_dreamer.config import load_config  # noqa: E402

INK, INK2, GRID, BOX, ACCENT = "#191919", "#666666", "#e6e6e6", "#8c8c88", "#257de0"


def page(x, y):
    """Robot frame (m; x forward, y left) -> page (cm; right, up)."""
    return -100 * y, 100 * x


def where(x, y, sep=", "):
    parts = []
    if abs(x) > 1e-6:
        parts.append("%d cm ahead" % round(100 * x) if x > 0 else "%d cm behind" % round(-100 * x))
    if abs(y) > 1e-6:
        parts.append("%d cm left" % round(100 * y) if y > 0 else "%d cm right" % round(-100 * y))
    return sep.join(parts)


def box_note(cx, cy, sx, sy):
    """Where a box's face nearest the start is, in cm."""
    if abs(cx) >= abs(cy):
        face = cx - sx / 2 if cx > 0 else -(cx + sx / 2)
        return "near face\n%d cm %s" % (round(100 * face), "ahead" if cx > 0 else "behind")
    face = cy - sy / 2 if cy > 0 else -(cy + sy / 2)
    a, b = cx - sx / 2, cx + sx / 2
    span = lambda v: "%d cm %s" % (round(abs(100 * v)), "ahead" if v > 0 else "behind")  # noqa: E731
    return "inner face\n%d cm %s,\nfrom %s\nto %s" % (round(100 * face), "left" if cy > 0 else "right",
                                                       span(a), span(b))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--config", default="configs/env/real_course_demo4.yaml", help="demo config: goals in run order")
    p.add_argument("--out", default="docs/figures/course_floor_marks.png")
    a = p.parse_args()

    task = load_config(a.config)["task"]
    demo = [tuple(g) for g in task["goal"]["sequence"]]
    every = [tuple(g) for g in task["goal"]["focus"]["goals"]]   # numbered 1-5 as in docs and configs
    radius = float(task["goal_radius"])
    x0, x1, y0, y1 = task["bounds"]
    margin = float(task.get("collision_dist", 0.35))

    fig, ax = plt.subplots(figsize=(11, 10.5))
    fig.subplots_adjust(left=0.115, right=0.62, top=0.85, bottom=0.07)
    ax.set_aspect("equal")
    for s in ax.spines.values():
        s.set_visible(False)

    # grid every 10 cm, labels every 50 cm
    lo_x, hi_x = page(0, y1 + margin + 0.1)[0], page(0, y0 - margin - 0.1)[0]
    lo_y, hi_y = 100 * (x0 - margin - 0.1), 100 * (x1 + margin + 0.1)
    for v in range(int(math.floor(lo_x / 10)) * 10, int(hi_x) + 1, 10):
        ax.axvline(v, color=GRID, lw=0.6 if v % 50 else 1.0, zorder=0)
    for v in range(int(math.floor(lo_y / 10)) * 10, int(hi_y) + 1, 10):
        ax.axhline(v, color=GRID, lw=0.6 if v % 50 else 1.0, zorder=0)
    ax.set_xlim(lo_x, hi_x)
    ax.set_ylim(lo_y, hi_y)
    ax.set_xticks(range(-150, 151, 50))
    ax.set_yticks(range(-150, 201, 50))
    ax.set_xticklabels([("%d left" % -v if v < 0 else "%d right" % v if v > 0 else "0") for v in range(-150, 151, 50)])
    ax.set_yticklabels([("%d behind" % -v if v < 0 else "%d ahead" % v if v > 0 else "0") for v in range(-150, 201, 50)])
    ax.tick_params(colors=INK2, labelsize=9, length=0)
    ax.set_xlabel("cm to the robot's left / right of the start cross", color=INK2, fontsize=10)
    ax.set_ylabel("cm ahead of / behind the start cross", color=INK2, fontsize=10)

    # area: the robot stays inside the bounds; keep the band around them clear of people and objects too
    bx, by = page(x0, y1)
    ax.add_patch(Rectangle((bx, by), 100 * (y1 - y0), 100 * (x1 - x0), fill=False, ls="--", lw=1.4, ec=INK2))
    ax.text(bx + 2, 100 * x1 - 4, "robot stays inside", color=INK2, fontsize=9, va="top")
    ox, oy = page(x0 - margin, y1 + margin)
    ax.add_patch(Rectangle((ox, oy), 100 * (y1 - y0 + 2 * margin), 100 * (x1 - x0 + 2 * margin),
                           fill=False, ls=":", lw=1.2, ec=INK2))
    ax.text(ox + 2, 100 * (x1 + margin) - 4, "keep clear: no people, bags or chairs", color=INK2, fontsize=9, va="top")

    # boxes
    for i, (cx, cy, sx, sy) in enumerate(task["obstacles"], 1):
        px, py = page(cx + sx / 2, cy + sy / 2)
        ax.add_patch(Rectangle((px, py - 100 * sx), 100 * sy, 100 * sx, fc=BOX, ec="none", zorder=2))
        ax.text(page(cx, cy)[0], page(cx, cy)[1], "box %d" % i, color="white", fontsize=9, ha="center",
                va="center", rotation=0 if sy > sx else 90, weight="bold", zorder=3)
        ax.text(px - 100 * sy - 3, page(cx, cy)[1], box_note(cx, cy, sx, sy), color=INK2, fontsize=8.5,
                ha="right", va="center", zorder=3)

    # robot at the start (TurtleBot3 Waffle Pi: 26.6 cm body, its centre 6.4 cm behind the wheel axle)
    ax.add_patch(Rectangle((-13.3, -19.7), 26.6, 26.6, fc="none", ec=INK, lw=1.2, zorder=3))
    for side in (-1, 1):
        ax.add_patch(Rectangle((side * 14.35 - 1.8, -3.3), 3.6, 6.6, fc=INK, ec="none", zorder=3))
    ax.annotate("", xy=(0, 30), xytext=(0, 9), arrowprops=dict(arrowstyle="-|>", color=INK, lw=1.6), zorder=3)
    ax.plot([-6, 6], [0, 0], color=INK, lw=2, zorder=4)
    ax.plot([0, 0], [-6, 6], color=INK, lw=2, zorder=4)
    ax.text(0, -24, "START: + under the\nmiddle of the wheel axle,\nfacing the middle of box 1",
            color=INK, fontsize=9, va="top", ha="center")

    # goals
    order = {g: k for k, g in enumerate(demo, 1)}
    for n, g in enumerate(every, 1):
        px, py = page(*g)
        in_demo = g in order
        c = ACCENT if in_demo else INK2
        ax.add_patch(Circle((px, py), 100 * radius, fill=False, ec=c, lw=2 if in_demo else 1.2,
                            ls="-" if in_demo else "--", zorder=4))
        ax.plot([px - 5, px + 5], [py, py], color=c, lw=2, zorder=4)
        ax.plot([px, px], [py - 5, py + 5], color=c, lw=2, zorder=4)
        lx = px + (100 * radius + 3) * (1 if px >= 0 else -1)
        ax.text(lx, py + 6, "G%d" % n, color=INK, fontsize=13, weight="bold",
                ha="left" if px >= 0 else "right", va="center", zorder=5)
        ax.text(lx, py + 0.5, where(*g, sep="\n") if in_demo else "not in this demo", color=INK2, fontsize=8.5,
                ha="left" if px >= 0 else "right", va="top", zorder=5)

    fig.text(0.07, 0.955, "Where to mark the floor for the course demo", fontsize=16, weight="bold", color=INK)
    fig.text(0.07, 0.925, "Top view, standing behind the robot at the start. Grid: 10 cm. Drawn to scale.",
             fontsize=10.5, color=INK2)
    fig.text(0.07, 0.902, "Each goal: a + at the point and a circle of radius %d cm around it. The robot has reached"
             % round(100 * radius), fontsize=10.5, color=INK2)
    fig.text(0.07, 0.881, "a goal when the middle of its wheel axle is inside the circle, so the circle stays visible "
             "around it on video.", fontsize=10.5, color=INK2)

    # measuring table
    rows = [("goal", "from the start cross", "straight")]
    for n, g in enumerate(every, 1):
        if g in order:
            rows.append(("G%d" % n, where(*g), "%d cm" % round(100 * math.hypot(*g))))
    y = 0.83
    fig.text(0.65, y, "Measurements", fontsize=11, weight="bold", color=INK)
    y -= 0.04
    for i, (a_, b_, c_) in enumerate(rows):
        w = "bold" if i == 0 else "normal"
        col = INK2 if i == 0 else INK
        fig.text(0.65, y, a_, fontsize=10.5, weight=w, color=col)
        fig.text(0.70, y, b_, fontsize=10.5, weight=w, color=col)
        fig.text(0.905, y, c_, fontsize=10.5, weight=w, color=col)
        y -= 0.033
    y -= 0.02
    notes = [
        "Demo order: " + ", ".join("G%d" % (every.index(g) + 1) for g in demo) + ",",
        "back to the start in between.",
        "Draw the start + first, under the wheel axle.",
        "Then mark the line from it to the middle of box 1:",
        "every 'ahead' distance is along that line,",
        "every 'right' distance is square to it.",
        "Square corner check (3-4-5): 60 cm ahead and",
        "80 cm right are 100 cm apart.",
        "Check each goal with the straight-line distance.",
        "Trace each box's outline on the floor too,",
        "so a bumped box goes back to the same spot.",
    ]
    for t in notes:
        fig.text(0.65, y, t, fontsize=9.5, color=INK2)
        y -= 0.024

    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=150)
    print("wrote", out)


if __name__ == "__main__":
    main()
