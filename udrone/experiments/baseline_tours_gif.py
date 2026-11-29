#!/usr/bin/env python3
"""Sped-up GIF of the ten Kiwanis baseline tours from states.csv.

Top-down ENU: AUV trail coloured by phase, boat as a marker, bed tag and
hoop marked. Trials play in order. Renders frames to a temp dir, then
assembles with Pillow (faster than matplotlib's PillowWriter).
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

PHASE_COLOR = {
    "idle": "#9aa0a6",
    "dock": "#5c6bc0",
    "approach": "#26a69a",
    "approach_tag": "#26a69a",
    "hoop": "#ef6c00",
    "rendezvous": "#8e24aa",
    "hold": "#78909c",
    "": "#bdbdbd",
}
TAG_XY = (5.0, 4.0)
HOOP_XY = (6.0, 0.0)
NEST_XY = (0.0, 0.0)


def load_index(root):
    out = {}
    with open(os.path.join(root, "index.jsonl")) as f:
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


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--root", default="/tmp/coral_baseline_20261128/tree")
    p.add_argument("--out", default="/tmp/coral_baseline/baseline_tours.gif")
    p.add_argument("--stride", type=int, default=40, help="keep 1 of N (~10 Hz) samples")
    p.add_argument("--fps", type=int, default=12)
    p.add_argument("--hold", type=int, default=6, help="end-of-trial pause frames")
    p.add_argument("--dpi", type=int, default=90)
    args = p.parse_args()

    index = load_index(args.root)
    trials = []
    all_x, all_y = [], []
    total_s = 0.0
    for n in range(1, 11):
        full = load_trial(args.root, n)
        if full:
            total_s += full[-1]["t"] - full[0]["t"]
        rows = subsample(full, args.stride)
        trials.append((n, rows, index.get(n, {})))
        for r in rows:
            all_x.extend([r["ax"], r["bx"]])
            all_y.extend([r["ay"], r["by"]])
    all_x.extend([TAG_XY[0], HOOP_XY[0], NEST_XY[0]])
    all_y.extend([TAG_XY[1], HOOP_XY[1], NEST_XY[1]])
    pad = 1.5
    xmin, xmax = min(all_x) - pad, max(all_x) + pad
    ymin, ymax = min(all_y) - pad, max(all_y) + pad

    tmp = tempfile.mkdtemp(prefix="baseline_gif_")
    paths = []
    try:
        fig, ax = plt.subplots(figsize=(7.0, 6.0))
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
        trail_line, = ax.plot([], [], lw=1.8, alpha=0.95, zorder=4)
        boat_pt, = ax.plot([], [], marker="^", ms=9, color="#ffeb3b", linestyle="None", zorder=5)
        auv_pt, = ax.plot([], [], marker="o", ms=7, color="#80deea", linestyle="None", zorder=5)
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

        fi = 0
        for n, rows, info in trials:
            if not rows:
                continue
            result = info.get("result", "?")
            ok = "complete" if result == "complete" else result
            for i, row in enumerate(rows):
                xs = [r["ax"] for r in rows[: i + 1]]
                ys = [r["ay"] for r in rows[: i + 1]]
                phase = row["phase"]
                trail_line.set_data(xs, ys)
                trail_line.set_color(PHASE_COLOR.get(phase, "#80cbc4"))
                boat_pt.set_data([row["bx"]], [row["by"]])
                auv_pt.set_data([row["ax"]], [row["ay"]])
                title.set_text(
                    f"trial {n:02d}/10  {ok}   {phase}   "
                    f"t={row['t']:.0f}s   latch={row['latch'] or '-'}"
                )
                path = os.path.join(tmp, f"f{fi:05d}.png")
                fig.savefig(path, dpi=args.dpi, facecolor=fig.get_facecolor())
                paths.append(path)
                fi += 1
            # end pause
            for _ in range(args.hold):
                path = os.path.join(tmp, f"f{fi:05d}.png")
                fig.savefig(path, dpi=args.dpi, facecolor=fig.get_facecolor())
                paths.append(path)
                fi += 1
            print(f"trial {n:02d}: {len(rows)} frames", flush=True)
        plt.close(fig)

        if not paths:
            raise SystemExit("no frames")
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
        gif_s = len(paths) / float(args.fps)
        size = os.path.getsize(args.out)
        print(
            f"wrote {args.out}  frames={len(paths)}  "
            f"stride={args.stride}  fps={args.fps}  "
            f"bytes={size}  sim_s={total_s:.0f}  gif_s={gif_s:.1f}  "
            f"speedup~{total_s / gif_s:.0f}x"
        )
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    main()
