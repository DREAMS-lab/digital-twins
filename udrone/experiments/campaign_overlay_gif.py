#!/usr/bin/env python3
"""Sped-up overlay GIF from a mission / CEM / baseline campaign states.csv set.

Discovers trial_NN / episode_NN / candidate_NN folders under --root.
Writes into papers/coral-preprint/ by default when --out ends there.
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import os
import re
import shutil
import tempfile

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
from PIL import Image

TRIAL_COLORS = [
    "#e6194b", "#3cb44b", "#4363d8", "#f58231", "#911eb4",
    "#42d4f4", "#f032e6", "#bfef45", "#fabed4", "#469990",
    "#e6beff", "#9A6324", "#fffac8", "#800000", "#aaffc3",
]
TAG_XY = (5.0, 4.0)
HOOP_XY = (6.0, 0.0)
NEST_XY = (0.0, 0.0)
FOLDER_RE = re.compile(r"^[A-Za-z][A-Za-z0-9]*_\d+$")


def discover(root):
    found = []
    for name in sorted(os.listdir(root)):
        m = FOLDER_RE.match(name)
        if not m:
            continue
        path = os.path.join(root, name, "states.csv")
        if not os.path.isfile(path):
            # paired promotion: block_NN/{challenger,incumbent}/episode_00
            for sub in glob.glob(os.path.join(root, name, "*", "episode_*", "states.csv")):
                found.append((name + "/" + os.path.relpath(os.path.dirname(sub), root),
                              os.path.dirname(sub)))
            continue
        found.append((name, os.path.dirname(path)))
    return found


def load_rows(states_path, stride):
    rows = []
    with open(states_path) as f:
        for row in csv.DictReader(f):
            try:
                rows.append({
                    "t": float(row["t_rel"]),
                    "ax": float(row["auv_x"]),
                    "ay": float(row["auv_y"]),
                    "bx": float(row["boat_x"]),
                    "by": float(row["boat_y"]),
                })
            except (TypeError, ValueError, KeyError):
                continue
    if stride > 1 and len(rows) > 2:
        out = rows[::stride]
        if out[-1] is not rows[-1]:
            out.append(rows[-1])
        rows = out
    return rows


def at_progress(rows, u):
    if not rows:
        return None, 0
    if u <= 0:
        return rows[0], 0
    if u >= 1:
        return rows[-1], len(rows) - 1
    t0, t1 = rows[0]["t"], rows[-1]["t"]
    target = t0 + u * (t1 - t0)
    best_i, best_d = 0, abs(rows[0]["t"] - target)
    for i, r in enumerate(rows):
        d = abs(r["t"] - target)
        if d < best_d:
            best_i, best_d = i, d
    return rows[best_i], best_i


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--root", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--title", default="CoRAL mission campaign")
    p.add_argument("--stride", type=int, default=30)
    p.add_argument("--frames", type=int, default=90)
    p.add_argument("--fps", type=int, default=12)
    p.add_argument("--hold", type=int, default=10)
    p.add_argument("--dpi", type=int, default=100)
    p.add_argument("--max", type=int, default=16, help="max trails to overlay")
    args = p.parse_args()

    found = discover(args.root)[: args.max]
    if not found:
        raise SystemExit(f"no states.csv under {args.root}")

    trials = []
    all_x, all_y = [], []
    for i, (label, folder) in enumerate(found):
        rows = load_rows(os.path.join(folder, "states.csv"), args.stride)
        info = {}
        sp = os.path.join(folder, "summary.json")
        if os.path.isfile(sp):
            with open(sp) as f:
                info = json.load(f)
        color = TRIAL_COLORS[i % len(TRIAL_COLORS)]
        trials.append({"label": label, "rows": rows, "info": info, "color": color})
        for r in rows:
            all_x.extend([r["ax"], r["bx"]])
            all_y.extend([r["ay"], r["by"]])
    all_x.extend([TAG_XY[0], HOOP_XY[0], NEST_XY[0]])
    all_y.extend([TAG_XY[1], HOOP_XY[1], NEST_XY[1]])
    pad = 1.5
    xmin, xmax = min(all_x) - pad, max(all_x) + pad
    ymin, ymax = min(all_y) - pad, max(all_y) + pad

    tmp = tempfile.mkdtemp(prefix="campaign_gif_")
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
        ax.add_patch(Circle(NEST_XY, 10.0, fill=False, ec="#4caf50", lw=0.8, ls=":", alpha=0.5))
        ax.plot(*TAG_XY, marker="s", ms=7, color="#eeeeee", zorder=3)
        ax.plot(
            [HOOP_XY[0], HOOP_XY[0]],
            [HOOP_XY[1] - 0.5, HOOP_XY[1] + 0.5],
            color="#ff9800", lw=3, solid_capstyle="round", zorder=3,
        )
        ax.plot(*NEST_XY, marker="o", ms=5, color="#90caf9", zorder=3)

        trail_a, trail_b, auv_pts, boat_pts = [], [], [], []
        for tr in trials:
            (la,) = ax.plot([], [], color=tr["color"], lw=1.4, alpha=0.85, zorder=4,
                            label=tr["label"])
            (lb,) = ax.plot([], [], color=tr["color"], lw=1.0, alpha=0.45, ls="--", zorder=3)
            (pa,) = ax.plot([], [], marker="o", ms=5, color=tr["color"],
                            linestyle="None", zorder=5)
            (pb,) = ax.plot([], [], marker="^", ms=5, color=tr["color"],
                            linestyle="None", zorder=5)
            trail_a.append(la)
            trail_b.append(lb)
            auv_pts.append(pa)
            boat_pts.append(pb)
        ax.legend(loc="lower right", fontsize=6, ncol=2, frameon=True,
                  facecolor="#0b1220", edgecolor="#3a4660", labelcolor="#c5cdd8")
        title = ax.text(
            0.02, 0.98, "", transform=ax.transAxes, va="top", ha="left",
            color="#f5f7fa", fontsize=11,
            bbox=dict(boxstyle="round,pad=0.35", fc="#0b1220", ec="#3a4660", alpha=0.9),
        )
        fig.tight_layout()

        n_anim = args.frames
        for fi in range(n_anim + args.hold):
            u = 1.0 if fi >= n_anim else fi / max(1, n_anim - 1)
            ok_n = 0
            hoop = any("hoop_pass" in tr["info"] for tr in trials)
            for i, tr in enumerate(trials):
                rows = tr["rows"]
                if not rows:
                    continue
                row, idx = at_progress(rows, u)
                trail_a[i].set_data([r["ax"] for r in rows[: idx + 1]],
                                    [r["ay"] for r in rows[: idx + 1]])
                trail_b[i].set_data([r["bx"] for r in rows[: idx + 1]],
                                    [r["by"] for r in rows[: idx + 1]])
                auv_pts[i].set_data([row["ax"]], [row["ay"]])
                boat_pts[i].set_data([row["bx"]], [row["by"]])
                if hoop:
                    ok_n += bool(tr["info"].get("hoop_pass"))
                elif tr["info"].get("latched"):
                    ok_n += 1
            word = "passed" if hoop else "latched"
            title.set_text(
                f"{args.title}  overlay  progress {100 * u:.0f}%   "
                f"{ok_n}/{len(trials)} {word}"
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
            args.out, save_all=True, append_images=imgs[1:],
            duration=duration, loop=0, optimize=False,
        )
        for im in imgs:
            im.close()
        print(f"wrote {args.out}  frames={len(paths)}  trails={len(trials)}  "
              f"bytes={os.path.getsize(args.out)}")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    main()
