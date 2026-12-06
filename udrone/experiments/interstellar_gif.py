#!/usr/bin/env python3
"""Sped-up GIF of one interstellar_docking episode.

Three panes on the same sim clock: top-down around otter_k (world frame, so
the boat is seen turning), depth of xudrone below the nest against time, and
the up camera frame with the tags the detector decoded (needs up_raw/ and
tags_up.jsonl in the episode folder; the pane is left out without them).

Usage:
  python3 interstellar_gif.py --episode /path/to/episode_07 \\
      --out papers/coral-preprint/interstellar_docking.gif
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image, ImageDraw

PONTOON_Y = 0.36       # drawn outline only: half spacing and length of the pontoons
PONTOON_LEN = 1.3
HULL_LEN = 0.6


def load(ep):
    rows = [r for r in csv.DictReader(open(os.path.join(ep, "states.csv"))) if r["boat_x"] and r["auv_x"]]
    cols = ("t_sim", "boat_x", "boat_y", "boat_z", "boat_yaw", "auv_x", "auv_y", "auv_z", "auv_yaw")
    s = {k: np.array([float(r[k]) for r in rows]) for k in cols}
    s["latch"] = [r["latch"] for r in rows]
    return s


def latch_index(latch):
    seen = False
    for i, v in enumerate(latch):
        if v == "detached":
            seen = True
        elif seen and v == "attached":
            return i
    return len(latch) - 1


def stage_times(ep, s, i_att):
    """Sim times at which spin_dock started its close, from the runner's verdict."""
    path = os.path.join(ep, "spin_dock_verdict.json")
    if not os.path.exists(path):
        return None
    v = json.load(open(path))
    if v.get("attach_s") is None or v.get("close_s") is None:
        return None
    return float(s["t_sim"][i_att]) - (float(v["attach_s"]) - float(v["close_s"]))


def rot(points, yaw, at):
    c, sn = math.cos(yaw), math.sin(yaw)
    return [(at[0] + c * x - sn * y, at[1] + sn * x + c * y) for x, y in points]


def up_frames(ep):
    d = os.path.join(ep, "up_raw")
    if not os.path.isdir(d):
        return [], {}
    frames = sorted((float(f[1:-4]), os.path.join(d, f)) for f in os.listdir(d) if f.endswith(".jpg"))
    tags = {}
    path = os.path.join(ep, "tags_up.jsonl")
    if os.path.exists(path):
        for line in open(path):
            m = json.loads(line)
            tags[m["stamp"]] = m["dets"]
    return frames, tags


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument("--episode", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--frames", type=int, default=110)
    p.add_argument("--fps", type=int, default=12)
    p.add_argument("--hold", type=int, default=12)
    p.add_argument("--pane", type=int, default=400)
    p.add_argument("--span", type=float, default=3.0, help="half width of the top-down pane (m)")
    p.add_argument("--lead-s", type=float, default=42.0, help="sim seconds shown before the latch")
    p.add_argument("--tail-s", type=float, default=7.0, help="sim seconds shown after the latch")
    p.add_argument("--title", default="")
    args = p.parse_args(argv)

    s = load(args.episode)
    i_att = latch_index(s["latch"])
    t_att = float(s["t_sim"][i_att])
    t_close = stage_times(args.episode, s, i_att)
    t0 = max(float(s["t_sim"][0]), t_att - args.lead_s)
    t1 = min(float(s["t_sim"][-1]), t_att + args.tail_s)
    below = s["boat_z"] - s["auv_z"]
    cam, tags = up_frames(args.episode)
    tag_t = sorted(tags)
    panes = 3 if cam else 2
    speed = (t1 - t0) / (args.frames / float(args.fps))
    title = args.title or os.path.basename(os.path.normpath(args.episode))

    out_frames = []
    for k in range(args.frames):
        t = t0 + (t1 - t0) * k / (args.frames - 1)
        i = int(np.searchsorted(s["t_sim"], t))
        i = min(i, len(s["t_sim"]) - 1)
        fig = plt.figure(figsize=(panes * args.pane / 100.0, (args.pane + 40) / 100.0), dpi=100)
        attached = s["latch"][i] == "attached" and i >= i_att
        stage = "latched" if attached else ("close" if t_close is not None and t >= t_close else "run-in")

        ax = fig.add_axes([0.04 / panes * 1.5, 0.08, 0.9 / panes, 0.8])
        bx, by, yaw = s["boat_x"][i], s["boat_y"][i], s["boat_yaw"][i]
        ax.set_xlim(bx - args.span, bx + args.span)
        ax.set_ylim(by - args.span, by + args.span)
        ax.set_aspect("equal")
        ax.set_facecolor("#0b1d2e")
        j0 = int(np.searchsorted(s["t_sim"], t0))
        ax.plot(s["auv_x"][j0:i + 1], s["auv_y"][j0:i + 1], color="#ffb300", lw=1.2, alpha=0.8)
        for side in (PONTOON_Y, -PONTOON_Y):
            pts = rot([(-PONTOON_LEN / 2, side - 0.12), (PONTOON_LEN / 2, side - 0.12),
                       (PONTOON_LEN / 2, side + 0.12), (-PONTOON_LEN / 2, side + 0.12)], yaw, (bx, by))
            ax.fill(*zip(*pts), color="#c9b037", alpha=0.9)
        deck = rot([(-0.45, -PONTOON_Y), (0.45, -PONTOON_Y), (0.45, PONTOON_Y), (-0.45, PONTOON_Y)], yaw, (bx, by))
        ax.fill(*zip(*deck), color="#5f6b73", alpha=0.9)
        nose = rot([(PONTOON_LEN / 2 + 0.05, 0.0), (PONTOON_LEN / 2 + 0.45, 0.0)], yaw, (bx, by))
        ax.plot(*zip(*nose), color="#ffffff", lw=1.5)
        ax_, ay_, ayaw = s["auv_x"][i], s["auv_y"][i], s["auv_yaw"][i]
        hull = rot([(-HULL_LEN / 2, -0.09), (HULL_LEN / 2 - 0.1, -0.09), (HULL_LEN / 2, 0.0),
                    (HULL_LEN / 2 - 0.1, 0.09), (-HULL_LEN / 2, 0.09)], ayaw, (ax_, ay_))
        ax.fill(*zip(*hull), color="#ff5252" if not attached else "#69f0ae", zorder=5)
        ax.set_title("top-down, otter_k turning", fontsize=9)
        ax.tick_params(labelsize=7)

        ax2 = fig.add_axes([(1.0 + 0.12) / panes, 0.12, 0.8 / panes, 0.76])
        sel = (s["t_sim"] >= t0) & (s["t_sim"] <= t)
        ax2.plot(s["t_sim"][sel] - t_att, below[sel], color="#1565c0", lw=1.6)
        ax2.set_xlim(t0 - t_att, t1 - t_att)
        ax2.set_ylim(2.2, -0.1)
        if t_close is not None:
            ax2.axvline(t_close - t_att, color="#ef6c00", lw=0.8, ls="--")
            ax2.text(t_close - t_att + 0.4, 2.1, "close", color="#ef6c00", fontsize=7)
        ax2.axvline(0.0, color="#2e7d32", lw=0.8, ls="--")
        ax2.text(0.4, 2.1, "latch", color="#2e7d32", fontsize=7)
        ax2.set_xlabel("sim time to latch (s)", fontsize=8)
        ax2.set_ylabel("xudrone below the nest (m)", fontsize=8)
        ax2.set_title(f"{stage}   below {below[i]:.2f} m", fontsize=9)
        ax2.tick_params(labelsize=7)
        ax2.grid(alpha=0.3)

        fig.suptitle(f"{title}   x{speed:.0f}", fontsize=9, x=0.01, ha="left")
        fig.canvas.draw()
        frame = Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy())
        plt.close(fig)

        if cam:
            ct, path = min(cam, key=lambda c: abs(c[0] - t))
            im = Image.open(path).convert("RGB")
            draw = ImageDraw.Draw(im)
            if tag_t:
                st = min(tag_t, key=lambda x: abs(x - ct))
                if abs(st - ct) < 0.25:
                    for d in tags[st]:
                        if "corners" in d:
                            pts = [tuple(c) for c in d["corners"]]
                            draw.line(pts + pts[:1], fill=(0, 255, 0), width=3)
                        draw.text((d["cx"] + 6, d["cy"] - 6), f"tag {d['id']}", fill=(0, 255, 0))
            w = args.pane - 16
            im = im.resize((w, int(w * im.height / im.width)))
            x0 = 2 * args.pane + 8
            frame.paste(im, (x0, 40 + (args.pane - im.height) // 2 - 10))
            ImageDraw.Draw(frame).text((x0, 22), "xudrone up camera", fill=(0, 0, 0))
        out_frames.append(frame)

    out_frames += [out_frames[-1]] * args.hold
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    pal = out_frames[len(out_frames) // 2].quantize(colors=128, method=Image.Quantize.MEDIANCUT)
    q = [f.quantize(palette=pal, dither=Image.Dither.NONE) for f in out_frames]
    q[0].save(args.out, save_all=True, append_images=q[1:], duration=int(1000 / args.fps), loop=0, optimize=True)
    print(f"wrote {args.out}: {len(out_frames)} frames, sim {t1 - t0:.0f} s at x{speed:.0f}, "
          f"{os.path.getsize(args.out) / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
