#!/usr/bin/env python3
"""Approach figures for the moonfall-dreams tech report (section "Approach on a side tag").

    approach_figures.py LOG_DIR OUT_DIR [HUD_GRID.png]

LOG_DIR holds the approach runs' moonfall_dock JSONL logs (app_*.jsonl, llm_*.jsonl). Writes
approach_geometry.pdf, approach_runs.pdf and, if a HUD grid image is given, approach_hud.png.
Prints the per-run table used in the text.
"""
import glob
import json
import math
import os
import shutil
import sys

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Polygon, Rectangle  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "moonfall"))
import mk_models as mk  # noqa: E402

HOLD_D = 1.5
START_X = -10.0
W, H = 640, 480
FWD_HFOV, UP_HFOV = mk.FWD_CAM["hfov"], 1.6
DEAD_BAND = (47.0, 58.0)
RHO_HANDOVER = HOLD_D / math.tan(math.radians(40.0))
LABELS = {"app_vis3": "+10, seed 1", "app_c1": "+10, seed 2", "app_c2": "+10, seed 3",
          "app_c3": "-15, seed 4", "app_c4": "+5, seed 5", "llm_20261206_142354": "+10, chat"}


def half_vfov(hfov):
    fx = (W / 2) / math.tan(hfov / 2)
    return math.atan((H / 2) / fx)


def load(path):
    with open(path) as f:
        return [json.loads(line) for line in f if line.strip()]


def side_tag_fixes(rows):
    """(t, true range, relative range error) for each logged row with a fresh side-tag fix."""
    out = []
    for r in rows:
        age = r.get("fwd_fix_age_s")
        if age is None or age > 0.12 or 13 not in (r.get("fwd_fix_ids") or []):
            continue
        tp = np.array(r["truth_rel_p"])
        rng = float(np.linalg.norm(tp))
        out.append((r["t"], rng, float(np.linalg.norm(np.array(r["fwd_fix_p"]) - tp)) / rng))
    return out


def horiz_to_hold(r):
    p = r["chaser_p"]
    return math.hypot(p[0], p[1])


def geometry(out):
    fig, ax = plt.subplots(figsize=(7.2, 2.9))
    # station: plate, wings, side tag
    ax.add_patch(Rectangle((-0.45, -0.05), 0.9, 0.18, fc="#cccccc", ec="k", lw=0.6))
    ax.plot([-1.6, 1.6], [0.04, 0.04], color="#4a6fa5", lw=3, solid_capstyle="butt")
    tag = mk.SIDE_TAG
    n = np.array([math.sin(tag["pitch"]), math.cos(tag["pitch"])])        # tag normal in (x, z)
    t_dir = np.array([n[1], -n[0]])
    c = np.array([tag["x"], tag["z"]])
    a, b = c - t_dir * tag["edge"] / 2, c + t_dir * tag["edge"] / 2
    ax.plot([a[0], b[0]], [a[1], b[1]], color="k", lw=3)
    ax.annotate("side tag 13", c, xytext=(-2.2, 0.6), fontsize=8, ha="right",
                arrowprops=dict(arrowstyle="-", lw=0.6))
    ax.annotate("", c + n * 0.9, c, arrowprops=dict(arrowstyle="->", lw=0.8))
    # path, hold, handover point
    ax.plot([START_X, 0], [-HOLD_D, -HOLD_D], "k--", lw=0.8)
    ax.plot(START_X, -HOLD_D, "ks", ms=6)
    ax.plot(0, -HOLD_D, "ko", ms=5)
    ax.plot(-RHO_HANDOVER, -HOLD_D, "kv", ms=6)
    ax.text(START_X, -HOLD_D - 0.2, "start (10 m behind)", fontsize=8, ha="left", va="top")
    ax.text(0.1, -HOLD_D - 0.2, "hold", fontsize=8, va="top")
    ax.text(-RHO_HANDOVER, -HOLD_D - 0.2, "handover (1.79 m)", fontsize=8, ha="center", va="top")
    # forward camera cone from a mid-approach chaser position, up camera cone from the hold
    xc = -5.0
    hv = half_vfov(FWD_HFOV)
    pitch = mk.FWD_CAM["pitch_up"]
    for e in (pitch - hv, pitch + hv):
        ax.plot([xc, xc + 6 * math.cos(e)], [-HOLD_D, -HOLD_D + 6 * math.sin(e)], color="#3182bd", lw=0.7)
    ax.add_patch(Polygon([[xc, -HOLD_D], [xc + 6 * math.cos(pitch - hv), -HOLD_D + 6 * math.sin(pitch - hv)],
                          [xc + 6 * math.cos(pitch + hv), -HOLD_D + 6 * math.sin(pitch + hv)]],
                         fc="#3182bd", alpha=0.12, lw=0))
    ax.text(xc + 0.2, -HOLD_D + 0.15, "forward camera", fontsize=8, color="#3182bd")
    hu = half_vfov(UP_HFOV)
    for e in (math.pi / 2 - hu, math.pi / 2 + hu):
        ax.plot([0, 2 * math.cos(e)], [-HOLD_D, -HOLD_D + 2 * math.sin(e)], color="#31a354", lw=0.7)
    ax.text(0.45, -0.75, "up camera", fontsize=8, color="#31a354")
    # dead band, as lines of sight from the station
    for e in DEAD_BAND:
        x = -HOLD_D / math.tan(math.radians(e))
        ax.plot([0, x], [0, -HOLD_D], color="#e6550d", lw=0.6, ls=":")
    ax.text(-1.55, -1.05, "no view\n47-58$^\\circ$", fontsize=7, color="#e6550d", ha="right")
    ax.set_xlim(-10.6, 2.0)
    ax.set_ylim(-2.1, 1.0)
    ax.set_aspect("equal")
    ax.set_xlabel("along-track $X$ (m)")
    ax.set_ylabel("radial $Z$ (m)")
    fig.tight_layout()
    fig.savefig(os.path.join(out, "approach_geometry.pdf"))
    plt.close(fig)


def runs_figure(runs, out):
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(7.2, 3.0), gridspec_kw={"width_ratios": [1.6, 1]})
    for name, rows in runs:
        if not any(r.get("prior_err") for r in rows[:2]):
            continue
        t = [r["t"] for r in rows]
        d = [horiz_to_hold(r) for r in rows]
        line, = a1.plot(t, d, lw=0.9, label=LABELS.get(name, name))
        fx = side_tag_fixes(rows)
        by_t = dict(zip(t, d))
        a1.plot([f[0] for f in fx], [by_t[f[0]] for f in fx], ".", ms=1.5, color=line.get_color())
        a2.plot([f[1] for f in fx], [100 * f[2] for f in fx], ".", ms=2, color=line.get_color())
    a1.axhline(RHO_HANDOVER, color="k", lw=0.5, ls="--")
    a1.text(2, RHO_HANDOVER + 0.15, "handover", fontsize=7)
    a1.set_xlabel("mission time (s)")
    a1.set_ylabel("horizontal distance to hold (m, truth)")
    a1.set_xlim(0, 120)
    a1.legend(fontsize=6, ncol=2)
    a2.set_xlabel("true range to station (m)")
    a2.set_ylabel("side-tag fix error (% of range)")
    a2.set_ylim(0, 12)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "approach_runs.pdf"))
    plt.close(fig)


def table(runs):
    print(f"{'run':28s} prior  lock  handover  hold  docked  sightings  relock")
    for name, rows in runs:
        first = {}
        for r in rows:
            first.setdefault(r["stage"], r["t"])
        pe = rows[0].get("prior_err")
        prior = f"{math.hypot(*pe):.2f}" if pe else "  -  "
        lock = next((r["t"] for r in rows if r.get("locked")), None)
        relock = max(r.get("rejects", 0) for r in rows) >= 15
        ho = first.get("transfer", 0) - first.get("handover", 0)
        print(f"{name:28s} {prior}  {lock if lock is not None else '-':>4}  {ho:6.1f}s  {first.get('hold', 0):4.0f}"
              f"  {first.get('docked', 0):6.0f}  {len(side_tag_fixes(rows)):9d}  {'yes' if relock else 'no'}")
    allfx = [f for _, rows in runs for f in side_tag_fixes(rows)]
    for lo, hi in ((7, 11), (4, 7), (1.5, 4)):
        e = sorted(f[2] for f in allfx if lo <= f[1] < hi)
        if e:
            print(f"range {lo}-{hi} m: {len(e)} fixes, median error {100 * e[len(e) // 2]:.1f}% of range")


def main():
    log_dir, out = sys.argv[1], sys.argv[2]
    os.makedirs(out, exist_ok=True)
    runs = [(os.path.basename(p)[:-6], load(p)) for p in sorted(glob.glob(os.path.join(log_dir, "*.jsonl")))]
    geometry(out)
    runs_figure(runs, out)
    table(runs)
    if len(sys.argv) > 3:
        shutil.copy(sys.argv[3], os.path.join(out, "approach_hud.png"))


if __name__ == "__main__":
    main()
