#!/usr/bin/env python3
"""Sped-up synced GIF: 2D top-down | iso | Gazebo viewport | HUD.

Reads one episode folder with states.csv and optional views/{gz,hud,manifest.csv}.
All four panes advance on the same normalised progress so they stay aligned.

Usage:
  python3 campaign_synced_gif.py --episode /path/to/episode_00 \\
      --out papers/coral-preprint/full_loop_synced.gif
"""
from __future__ import annotations

import argparse
import csv
import os
import shutil
import tempfile

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
from matplotlib.patches import Circle
from PIL import Image

TAG_XY = (5.0, 4.0)
HOOP_XY = (6.0, 0.0)
NEST_XY = (0.0, 0.0)
PHASE_COLOR = {
    "idle": "#9aa0a6",
    "dock": "#5c6bc0",
    "approach": "#26a69a",
    "approach_tag": "#26a69a",
    "hoop": "#ef6c00",
    "rendezvous": "#8e24aa",
    "circle": "#4caf50",
    "hold": "#78909c",
    "": "#bdbdbd",
}


def load_states(path, stride=1):
    rows = []
    with open(path) as f:
        for row in csv.DictReader(f):
            try:
                rows.append({
                    "t": float(row["t_rel"]),
                    "t_wall": float(row["t_wall"]) if row.get("t_wall") else None,
                    "phase": (row.get("phase") or "idle").strip() or "idle",
                    "ax": float(row["auv_x"]), "ay": float(row["auv_y"]),
                    "az": float(row["auv_z"]),
                    "bx": float(row["boat_x"]), "by": float(row["boat_y"]),
                    "bz": float(row["boat_z"]),
                })
            except (TypeError, ValueError, KeyError):
                continue
    if stride > 1 and len(rows) > 2:
        out = rows[::stride]
        if out[-1] is not rows[-1]:
            out.append(rows[-1])
        return out
    return rows


def load_manifest(views_dir):
    path = os.path.join(views_dir, "manifest.csv")
    if not os.path.isfile(path):
        return []
    rows = []
    with open(path) as f:
        for row in csv.DictReader(f):
            try:
                rows.append({
                    "t_rel": float(row["t_rel"]),
                    "t_wall": float(row["t_wall"]),
                    "gz": row.get("gz") or "",
                    "hud": row.get("hud") or "",
                })
            except (TypeError, ValueError, KeyError):
                continue
    return rows


def at_progress(rows, u, key="t"):
    if not rows:
        return None, 0
    if u <= 0:
        return rows[0], 0
    if u >= 1:
        return rows[-1], len(rows) - 1
    t0, t1 = rows[0][key], rows[-1][key]
    target = t0 + u * (t1 - t0)
    best_i, best_d = 0, abs(rows[0][key] - target)
    for i, r in enumerate(rows):
        d = abs(r[key] - target)
        if d < best_d:
            best_i, best_d = i, d
    return rows[best_i], best_i


def blank(size, label):
    im = Image.new("RGB", size, (18, 24, 40))
    # Tiny label via matplotlib would be heavy; keep solid for missing panes.
    return im


def load_view(path, size):
    if not path or not os.path.isfile(path):
        return blank(size, "")
    try:
        im = Image.open(path).convert("RGB")
        return im.resize(size, Image.BILINEAR)
    except OSError:
        return blank(size, "")


def render_2d(rows, idx, size, xlim, ylim):
    fig, ax = plt.subplots(figsize=(size[0] / 100, size[1] / 100), dpi=100)
    fig.patch.set_facecolor("#0b1220")
    ax.set_facecolor("#121a2b")
    for spine in ax.spines.values():
        spine.set_color("#3a4660")
    ax.tick_params(colors="#c5cdd8", labelsize=7)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlim(*xlim)
    ax.set_ylim(*ylim)
    ax.grid(True, color="#243049", linewidth=0.5)
    ax.add_patch(Circle(NEST_XY, 0.35, fill=False, ec="#90caf9", lw=1.0, ls="--"))
    ax.add_patch(Circle(NEST_XY, 10.0, fill=False, ec="#4caf50", lw=0.7, ls=":", alpha=0.45))
    ax.plot(*TAG_XY, marker="s", ms=5, color="#eeeeee")
    ax.plot([HOOP_XY[0], HOOP_XY[0]], [HOOP_XY[1] - 0.5, HOOP_XY[1] + 0.5],
            color="#ff9800", lw=2.5)
    trail = rows[: idx + 1]
    if trail:
        ax.plot([r["bx"] for r in trail], [r["by"] for r in trail],
                color="#90caf9", lw=1.0, alpha=0.55, ls="--")
        cols = [PHASE_COLOR.get(r["phase"], "#bdbdbd") for r in trail]
        for i in range(1, len(trail)):
            ax.plot(
                [trail[i - 1]["ax"], trail[i]["ax"]],
                [trail[i - 1]["ay"], trail[i]["ay"]],
                color=cols[i], lw=1.6,
            )
        r = trail[-1]
        ax.plot(r["ax"], r["ay"], marker="o", ms=6, color=cols[-1])
        ax.plot(r["bx"], r["by"], marker="^", ms=6, color="#90caf9")
    ax.set_title("2D top-down", color="#f5f7fa", fontsize=9, pad=4)
    fig.tight_layout(pad=0.3)
    tmp = tempfile.NamedTemporaryFile(suffix=".png", delete=False)
    fig.savefig(tmp.name, dpi=100, facecolor=fig.get_facecolor())
    plt.close(fig)
    im = Image.open(tmp.name).convert("RGB").resize(size, Image.BILINEAR)
    os.unlink(tmp.name)
    return im


def render_iso(rows, idx, size):
    fig = plt.figure(figsize=(size[0] / 100, size[1] / 100), dpi=100)
    fig.patch.set_facecolor("#0b1220")
    ax = fig.add_subplot(111, projection="3d")
    ax.set_facecolor("#121a2b")
    trail = rows[: idx + 1]
    if trail:
        ax.plot([r["bx"] for r in trail], [r["by"] for r in trail],
                [r["bz"] for r in trail], color="#90caf9", lw=1.0, alpha=0.6)
        ax.plot([r["ax"] for r in trail], [r["ay"] for r in trail],
                [r["az"] for r in trail], color="#ef6c00", lw=1.6)
        r = trail[-1]
        ax.scatter([r["ax"]], [r["ay"]], [r["az"]], c="#ef6c00", s=20)
        ax.scatter([r["bx"]], [r["by"]], [r["bz"]], c="#90caf9", s=20, marker="^")
    ax.scatter([TAG_XY[0]], [TAG_XY[1]], [-9.5], c="#eeeeee", s=18, marker="s")
    ax.scatter([HOOP_XY[0]], [HOOP_XY[1]], [-4.6], c="#ff9800", s=30)
    ax.view_init(elev=28, azim=-55)
    ax.set_xlabel("E", color="#c5cdd8", fontsize=7)
    ax.set_ylabel("N", color="#c5cdd8", fontsize=7)
    ax.set_zlabel("U", color="#c5cdd8", fontsize=7)
    ax.tick_params(colors="#c5cdd8", labelsize=6)
    ax.set_title("iso", color="#f5f7fa", fontsize=9, pad=4)
    try:
        ax.set_box_aspect((1, 1, 0.45))
    except Exception:
        pass
    fig.tight_layout(pad=0.2)
    tmp = tempfile.NamedTemporaryFile(suffix=".png", delete=False)
    fig.savefig(tmp.name, dpi=100, facecolor=fig.get_facecolor())
    plt.close(fig)
    im = Image.open(tmp.name).convert("RGB").resize(size, Image.BILINEAR)
    os.unlink(tmp.name)
    return im


def label_pane(im, text):
    # Draw a small bar via a tiny matplotlib strip composited at top.
    bar = Image.new("RGB", (im.width, 18), (11, 18, 32))
    im2 = Image.new("RGB", (im.width, im.height + 18), (11, 18, 32))
    im2.paste(bar, (0, 0))
    im2.paste(im, (0, 18))
    # text baked with PIL if available default font
    try:
        from PIL import ImageDraw, ImageFont
        draw = ImageDraw.Draw(im2)
        draw.text((6, 2), text, fill=(245, 247, 250))
    except Exception:
        pass
    return im2


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--episode", required=True, help="episode_NN / candidate_NN folder")
    p.add_argument("--out", required=True)
    p.add_argument("--frames", type=int, default=90)
    p.add_argument("--fps", type=int, default=12)
    p.add_argument("--hold", type=int, default=8)
    p.add_argument("--stride", type=int, default=5, help="states.csv subsample before interp")
    p.add_argument("--pane", type=int, default=360, help="pane width/height px")
    p.add_argument("--title", default="")
    args = p.parse_args()

    states_path = os.path.join(args.episode, "states.csv")
    if not os.path.isfile(states_path):
        raise SystemExit(f"no states.csv in {args.episode}")
    rows = load_states(states_path, stride=args.stride)
    if not rows:
        raise SystemExit("empty states")
    views_dir = os.path.join(args.episode, "views")
    manifest = load_manifest(views_dir)
    pad = 1.5
    xs = [r["ax"] for r in rows] + [r["bx"] for r in rows] + [TAG_XY[0], HOOP_XY[0], 0]
    ys = [r["ay"] for r in rows] + [r["by"] for r in rows] + [TAG_XY[1], HOOP_XY[1], 0]
    xlim = (min(xs) - pad, max(xs) + pad)
    ylim = (min(ys) - pad, max(ys) + pad)
    pane = (args.pane, args.pane)

    tmp = tempfile.mkdtemp(prefix="synced_gif_")
    paths = []
    try:
        n_anim = args.frames
        for fi in range(n_anim + args.hold):
            u = 1.0 if fi >= n_anim else fi / max(1, n_anim - 1)
            row, idx = at_progress(rows, u, key="t")
            im2d = render_2d(rows, idx, pane, xlim, ylim)
            im_iso = render_iso(rows, idx, pane)
            # Match view frames by t_rel progress.
            if manifest:
                vr, _ = at_progress(manifest, u, key="t_rel")
                gz_path = os.path.join(views_dir, "gz", vr["gz"]) if vr["gz"] else ""
                hud_path = os.path.join(views_dir, "hud", vr["hud"]) if vr["hud"] else ""
            else:
                gz_path = hud_path = ""
            im_gz = load_view(gz_path, pane)
            im_hud = load_view(hud_path, pane)
            im_gz = label_pane(im_gz, "Gazebo viewport")
            im_hud = label_pane(im_hud, "HUD (/xudrone/hud/image)")
            # 2x2 collage
            w, h = im2d.size
            # labeled panes may be taller
            gh, hh = im_gz.size[1], im_hud.size[1]
            cell_h = max(h, gh, hh, im_iso.size[1])
            canvas = Image.new("RGB", (w * 2, cell_h * 2), (11, 18, 32))
            canvas.paste(im2d, (0, 0))
            canvas.paste(im_iso, (w, 0))
            canvas.paste(im_gz, (0, cell_h))
            canvas.paste(im_hud, (w, cell_h))
            # title strip
            title = args.title or os.path.basename(args.episode.rstrip("/\\"))
            strip = Image.new("RGB", (canvas.width, 22), (11, 18, 32))
            try:
                from PIL import ImageDraw
                ImageDraw.Draw(strip).text(
                    (8, 4),
                    f"{title}  progress {100 * u:.0f}%  t={row['t']:.1f}s  phase={row['phase']}",
                    fill=(245, 247, 250),
                )
            except Exception:
                pass
            out_im = Image.new("RGB", (canvas.width, canvas.height + 22), (11, 18, 32))
            out_im.paste(strip, (0, 0))
            out_im.paste(canvas, (0, 22))
            path = os.path.join(tmp, f"f{fi:04d}.png")
            out_im.save(path)
            paths.append(path)
            if fi % 20 == 0:
                print(f"frame {fi}/{n_anim + args.hold - 1}", flush=True)

        imgs = [Image.open(p).convert("P", palette=Image.ADAPTIVE, colors=160) for p in paths]
        duration = int(1000 / args.fps)
        os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
        imgs[0].save(
            args.out, save_all=True, append_images=imgs[1:],
            duration=duration, loop=0, optimize=False,
        )
        for im in imgs:
            im.close()
        print(f"wrote {args.out} frames={len(paths)} fps={args.fps} "
              f"bytes={os.path.getsize(args.out)} views={len(manifest)}", flush=True)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    main()
