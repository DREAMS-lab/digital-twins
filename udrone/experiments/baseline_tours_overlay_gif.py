#!/usr/bin/env python3
"""Sped-up GIF: all ten Kiwanis baseline tours overlaid on one top-down map.

Each trial is a coloured trail; all grow together by normalised progress
(0..1 of that trial's duration) so short and long tours finish together.
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import shutil
import tempfile

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
from PIL import Image

# Distinct colours for the ten trials (colourblind-friendlier set + extras).
TRIAL_COLORS = [
    "#e6194b", "#3cb44b", "#4363d8", "#f58231", "#911eb4",
    "#42d4f4", "#f032e6", "#bfef45", "#fabed4", "#469990",
]
TAG_XY = (5.0, 4.0)
HOOP_XY = (6.0, 0.0)
NEST_XY = (0.0, 0.0)


def load_index(root):
    out = {}
    path = os.path.join(root, "index.jsonl")
    if not os.path.isfile(path):
        return out
    with open(path) as f:
        for line in f:
            row = json.loads(line)
            out[int(row["trial"])] = row
    return out


def load_trial(root, n):
    path = os.path.join(root, f"trial_{n:02d}", "states.csv")
    rows = []
    with open(path) as f:
        for row in csv.DictReader(f):
            try:
                rows.append(
                    {
                        "t": float(row["t_rel"]),
                        "phase": (row.get("phase") or "idle").strip() or "idle",
                        "latch": row.get("latch") or "",
                        "ax": float(row["auv_x"]),
                        "ay": float(row["auv_y"]),
                        "bx": float(row["boat_x"]),
                        "by": float(row["boat_y"]),
                    }
                )
            except (TypeError, ValueError, KeyError):
                continue
    return rows


def subsample(rows, stride):
    if stride <= 1 or len(rows) <= 2:
        return rows
    out = rows[::stride]
    if out[-1] is not rows[-1]:
        out.append(rows[-1])
    return out


def at_progress(rows, u):
    """Sample pose at normalised progress u in [0, 1]."""
    if not rows:
        return None
    if u <= 0:
        return rows[0], 0
    if u >= 1:
        return rows[-1], len(rows) - 1
    t0, t1 = rows[0]["t"], rows[-1]["t"]
    target = t0 + u * (t1 - t0)
    # nearest index
    best_i, best_d = 0, abs(rows[0]["t"] - target)
    for i, r in enumerate(rows):
        d = abs(r["t"] - target)
        if d < best_d:
            best_i, best_d = i, d
    return rows[best_i], best_i


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--root", default="/tmp/coral_baseline_20261128/tree")
    p.add_argument("--out", default="/tmp/coral_baseline/baseline_tours_overlay.gif")
    p.add_argument("--stride", type=int, default=30, help="subsample each trial before interp")
    p.add_argument("--frames", type=int, default=90, help="animation frames (shared progress)")
    p.add_argument("--fps", type=int, default=12)
    p.add_argument("--hold", type=int, default=10, help="pause frames at the end")
    p.add_argument("--dpi", type=int, default=100)
    args = p.parse_args()

    index = load_index(args.root)
    trials = []
    all_x, all_y = [], []
    for n in range(1, 11):
        rows = subsample(load_trial(args.root, n), args.stride)
        info = index.get(n, {})
        trials.append({"n": n, "rows": rows, "info": info, "color": TRIAL_COLORS[n - 1]})
        for r in rows:
            all_x.extend([r["ax"], r["bx"]])
            all_y.extend([r["ay"], r["by"]])
    all_x.extend([TAG_XY[0], HOOP_XY[0], NEST_XY[0]])
    all_y.extend([TAG_XY[1], HOOP_XY[1], NEST_XY[1]])
    pad = 1.5
    xmin, xmax = min(all_x) - pad, max(all_x) + pad
    ymin, ymax = min(all_y) - pad, max(all_y) + pad

    tmp = tempfile.mkdtemp(prefix="baseline_overlay_")
    paths = []
    try:
        fig, ax = plt.subplots(figsize=(7.2, 6.4))
        fig.patch.set_facecolor("#0b1220")
        ax.set_facecolor("#121a2b")
        for spine in ax.spines.values():
            spine.set_color("#3a4660")
        ax.tick_params(colors="#c5cdd8", labelsize=8)
        ax.set_xlabel("east (m)", color="#c5cdd8")
        ax.set_ylabel("north (m)", color="#c5cdd8")
        ax.set_aspect("equal", adjustable="box")
        ax.set_xlim(xmin, xmax)
        ax.set_ylim(ymin, ymax)
        ax.grid(True, color="#243049", linewidth=0.6)
        ax.add_patch(Circle(NEST_XY, 0.35, fill=False, ec="#90caf9", lw=1.2, ls="--"))
        ax.plot(*TAG_XY, marker="s", ms=7, color="#eeeeee", zorder=3)
        ax.plot(
            [HOOP_XY[0], HOOP_XY[0]],
            [HOOP_XY[1] - 0.5, HOOP_XY[1] + 0.5],
            color="#ff9800",
            lw=3,
            solid_capstyle="round",
            zorder=3,
        )
        ax.plot(*NEST_XY, marker="o", ms=5, color="#90caf9", zorder=3)

        trail_lines = []
        auv_pts = []
        for tr in trials:
            (ln,) = ax.plot([], [], color=tr["color"], lw=1.5, alpha=0.85, zorder=4,
                            label=f"T{tr['n']:02d}")
            (pt,) = ax.plot([], [], marker="o", ms=5, color=tr["color"],
                            linestyle="None", zorder=5)
            trail_lines.append(ln)
            auv_pts.append(pt)

        ax.legend(
            loc="lower right",
            fontsize=7,
            ncol=2,
            frameon=True,
            facecolor="#0b1220",
            edgecolor="#3a4660",
            labelcolor="#c5cdd8",
        )
        title = ax.text(
            0.02,
            0.98,
            "",
            transform=ax.transAxes,
            va="top",
            ha="left",
            color="#f5f7fa",
            fontsize=11,
            bbox=dict(boxstyle="round,pad=0.35", fc="#0b1220", ec="#3a4660", alpha=0.9),
        )
        fig.tight_layout()

        n_anim = args.frames
        for fi in range(n_anim + args.hold):
            u = 1.0 if fi >= n_anim else fi / max(1, n_anim - 1)
            done = 0
            for i, tr in enumerate(trials):
                rows = tr["rows"]
                if not rows:
                    continue
                row, idx = at_progress(rows, u)
                xs = [r["ax"] for r in rows[: idx + 1]]
                ys = [r["ay"] for r in rows[: idx + 1]]
                trail_lines[i].set_data(xs, ys)
                auv_pts[i].set_data([row["ax"]], [row["ay"]])
                if u >= 1.0 and tr["info"].get("result") == "complete":
                    done += 1
            complete = sum(1 for tr in trials if tr["info"].get("result") == "complete")
            title.set_text(
                f"baseline nest tours  overlay  "
                f"progress {100 * u:.0f}%   "
                f"{complete}/10 complete (trial 02 hoop timeout)"
            )
            path = os.path.join(tmp, f"f{fi:04d}.png")
            fig.savefig(path, dpi=args.dpi, facecolor=fig.get_facecolor())
            paths.append(path)
            if fi % 20 == 0:
                print(f"frame {fi}/{n_anim + args.hold - 1}", flush=True)
        plt.close(fig)

        imgs = [Image.open(p).convert("P", palette=Image.ADAPTIVE, colors=128) for p in paths]
        duration = int(1000 / args.fps)
        os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
        imgs[0].save(
            args.out,
            save_all=True,
            append_images=imgs[1:],
            duration=duration,
            loop=0,
            optimize=False,
        )
        for im in imgs:
            im.close()
        print(f"wrote {args.out}  frames={len(paths)}  fps={args.fps}  "
              f"bytes={os.path.getsize(args.out)}")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    main()
