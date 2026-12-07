#!/usr/bin/env python3
"""Figure for the preprint: the camera-guided spin docks, from the logged poses.

Reads states.csv (10 Hz Gazebo poses of both vehicles) of the episodes of
results/interstellar_vision_20261205 that flew the committed guide (4-9) and
draws, for the spin_dock step of each:

  (a) xudrone in otter_k's frame, seen from above (the boat is drawn fixed,
      so the matched circle is a point and the close is the line into the nest);
  (b) horizontal distance from the nest against time before the latch;
  (c) depth below the nest against time before the latch.

    python3 udrone/experiments/spin_dock_figure.py \
        --root udrone/experiments/results/interstellar_vision_20261205 \
        --out papers/coral-preprint/spin_dock.pdf
"""
import argparse
import csv
import json
import math
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, Rectangle  # noqa: E402

EPISODES = (4, 5, 6, 7, 8, 9)
# Pontoons: 1.20 m long, 0.24 m across, centres 0.76 m apart.
PONTOON_L, PONTOON_W, PONTOON_Y = 1.20, 0.24, 0.38
RADIUS_M, BELOW_M, PASS_BELOW_M, GATE_M = 1.2, 1.0, 0.30, 0.55
WINDOW_S = 70.0
COLOURS = {4: "#1565c0", 5: "#c62828", 6: "#2e7d32", 7: "#ef6c00", 8: "#8e8e8e", 9: "#6a1b9a"}


def load(root, episode):
    d = os.path.join(root, f"episode_{episode:02d}")
    with open(os.path.join(d, "summary.json")) as f:
        summary = json.load(f)
    rows = []
    with open(os.path.join(d, "states.csv")) as f:
        for r in csv.DictReader(f):
            if r["phase"] != "spin_dock":
                continue
            rows.append(r)
    t, bx, by, rng, below, latch_t = [], [], [], [], [], None
    for r in rows:
        ts = float(r["t_sim"])
        if r["latch"] == "attached":
            if latch_t is None:
                latch_t = ts
            continue
        dx = float(r["auv_x"]) - float(r["boat_x"])
        dy = float(r["auv_y"]) - float(r["boat_y"])
        yaw = float(r["boat_yaw"])
        c, s = math.cos(yaw), math.sin(yaw)
        t.append(ts)
        bx.append(c * dx + s * dy)       # along the keel, forward
        by.append(-s * dx + c * dy)      # to port
        rng.append(math.hypot(dx, dy))
        below.append(float(r["boat_z"]) - float(r["auv_z"]))
    if latch_t is None:
        latch_t = t[-1]
    return {
        "episode": episode,
        "direction": (summary.get("spin") or {}).get("direction", "?"),
        "t": [x - latch_t for x in t], "bx": bx, "by": by, "range": rng, "below": below,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    eps = [load(a.root, e) for e in EPISODES]

    plt.rcParams.update({"font.size": 8, "font.family": "serif", "axes.linewidth": 0.6})
    fig, (ax0, ax1, ax2) = plt.subplots(
        1, 3, figsize=(7.1, 2.45), gridspec_kw={"width_ratios": [1.0, 1.25, 1.25]})

    # (a) the boat's frame
    for y in (-PONTOON_Y, PONTOON_Y):
        ax0.add_patch(Rectangle((-PONTOON_L / 2, y - PONTOON_W / 2), PONTOON_L, PONTOON_W,
                                facecolor="#d9d2b0", edgecolor="#7a7356", lw=0.6, zorder=1))
    ax0.add_patch(Circle((0, 0), RADIUS_M, fill=False, ls=(0, (3, 3)), lw=0.6, color="#555555", zorder=1))
    ax0.add_patch(Circle((0, 0), GATE_M, fill=False, lw=0.6, color="#000000", zorder=1))
    for e in eps:
        sel = [i for i, t in enumerate(e["t"]) if t >= -WINDOW_S]
        ax0.plot([e["bx"][i] for i in sel], [e["by"][i] for i in sel],
                 color=COLOURS[e["episode"]], lw=0.8, zorder=3)
    ax0.plot(0, 0, marker="+", color="k", ms=6, mew=0.9, zorder=4)
    ax0.set_aspect("equal")
    ax0.set_xlim(-2.4, 2.4)
    ax0.set_ylim(-2.4, 2.4)
    ax0.set_xlabel("ahead of the nest (m)")
    ax0.set_ylabel("to port of the nest (m)")
    ax0.set_title("(a) in the boat's frame", fontsize=8)

    # (b), (c) against time before the latch
    for e in eps:
        sel = [i for i, t in enumerate(e["t"]) if t >= -WINDOW_S]
        label = f"{e['episode']} {e['direction']}"
        ax1.plot([e["t"][i] for i in sel], [e["range"][i] for i in sel],
                 color=COLOURS[e["episode"]], lw=0.8, label=label)
        ax2.plot([e["t"][i] for i in sel], [e["below"][i] for i in sel],
                 color=COLOURS[e["episode"]], lw=0.8)
    ax1.axhline(RADIUS_M, color="#555555", ls=(0, (3, 3)), lw=0.6)
    ax1.set_xlim(-WINDOW_S, 0)
    ax1.set_ylim(0, 3.0)
    ax1.set_xlabel("simulated time before the latch (s)")
    ax1.set_ylabel("horizontal distance from the nest (m)")
    ax1.set_title("(b) onto the circle, then in", fontsize=8)
    for y in (BELOW_M, PASS_BELOW_M):
        ax2.axhline(y, color="#555555", ls=(0, (3, 3)), lw=0.6)
    ax2.set_xlim(-WINDOW_S, 0)
    ax2.set_ylim(1.9, 0.0)
    ax2.set_xlabel("simulated time before the latch (s)")
    ax2.set_ylabel("depth below the nest (m)")
    ax2.set_title("(c) rising under the boat", fontsize=8)
    for ax in (ax0, ax1, ax2):
        ax.tick_params(width=0.6, length=2.5)
        ax.grid(True, lw=0.3, color="#dddddd")
        ax.set_axisbelow(True)
    fig.tight_layout(pad=0.4, w_pad=1.0, rect=(0, 0.075, 1, 1))
    handles, labels = ax1.get_legend_handles_labels()
    fig.legend(handles, ["episode " + x for x in labels], fontsize=7, frameon=False, ncol=6,
               loc="lower center", handlelength=1.6, columnspacing=1.4, borderaxespad=0.1)
    fig.savefig(a.out)
    print("wrote", a.out)
    for e in eps:
        last2 = [b for t, b in zip(e["t"], e["below"]) if t >= -2.0]
        hold = sorted(r for t, r in zip(e["t"], e["range"]) if -25.0 <= t <= -10.0)
        print(f"episode {e['episode']} {e['direction']}: step {-e['t'][0]:.1f} s to latch; "
              f"range 10-25 s before the latch, median {hold[len(hold) // 2]:.2f} m "
              f"({hold[0]:.2f}-{hold[-1]:.2f}); below in the last 2 s "
              f"{min(last2):.2f}-{max(last2):.2f} m; range at the last sample {e['range'][-1]:.2f} m")


if __name__ == "__main__":
    main()
