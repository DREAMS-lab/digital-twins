#!/usr/bin/env python3
"""Compose the south pole demo reel: Gazebo (left) beside the AR HUD (right), stage captions, time warp.

    compose.py FRAMES_DIR OUT_DIR "RESULT TEXT"

Writes moonbase_reel.mp4 (1280 wide), moonbase_reel.gif (480 wide, 4 fps) and moonbase_poster.jpg.
Regolith under a moving camera compresses poorly: the MP4 is about 5.6 MB, the GIF about 4.2 MB.
"""
import json
import os
import subprocess
import sys

from PIL import Image, ImageDraw, ImageFont

SRC, OUT, RESULT = sys.argv[1], sys.argv[2], sys.argv[3]
FPS = 20
W = 1920
GUI_ASPECT = 1.30               # every Gazebo frame is centre-cropped to this (the desktop may resize mid-run)
BOTTOM = 70                     # the GUI's play buttons, cropped off
SPEED = {"takeoff": 3, "transit": 6, "survey": 12, "return": 6, "land": 3, "done": 2}
CAPTION = {
    "takeoff": "\u201cexecute south pole moonbase mission\u201d: moonfall lifts off the rover's pad",
    "transit": "The rover drives 45 m to the base's apron; moonfall climbs to 20 m",
    "survey": "Survey: 12 points on a 65 m ring round the DeepGIS lunar base, camera on the base",
    "return": "Return: moonfall flies back over the parked rover",
    "land": "Landing on the rover's pad",
    "done": "Latched on the rover: " + RESULT,
}
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"


def gui_frame(path, size):
    g = Image.open(path).convert("RGB")
    g = g.crop((0, 0, g.width, g.height - BOTTOM))
    if g.width / g.height > GUI_ASPECT:
        w = round(g.height * GUI_ASPECT)
        g = g.crop(((g.width - w) // 2, 0, (g.width + w) // 2, g.height))
    else:
        h = round(g.width / GUI_ASPECT)
        g = g.crop((0, (g.height - h) // 2, g.width, (g.height + h) // 2))
    return g.resize(size, Image.LANCZOS)


def main():
    meta = [json.loads(line) for line in open(os.path.join(SRC, "meta.jsonl"))]
    meta = [m for m in meta if m["stage"] and os.path.exists(os.path.join(SRC, f"hud_{m['i']:05d}.jpg"))]
    done = [k for k, m in enumerate(meta) if m["stage"] == "done"]
    if done:
        meta = meta[:done[0] + 20]                 # 8 s of the latched rover
    out_t, acc = [], 0.0
    for k, m in enumerate(meta):
        out_t.append(acc)
        if k + 1 < len(meta):
            acc += (meta[k + 1]["wall"] - m["wall"]) / SPEED.get(m["stage"], 6)
    total = out_t[-1]
    h0 = Image.open(os.path.join(SRC, f"hud_{meta[0]['i']:05d}.jpg"))
    # one row: gui (aspect GUI_ASPECT) + hud (its own aspect), both vid_h tall, W wide in all
    vid_h = round(W / (GUI_ASPECT + h0.width / h0.height)) // 2 * 2
    gw, hw = round(vid_h * GUI_ASPECT), W - round(vid_h * GUI_ASPECT)
    bar = 64
    H = vid_h + bar
    font, bold, small = ImageFont.truetype(FONT, 30), ImageFont.truetype(BOLD, 30), ImageFont.truetype(FONT, 22)
    os.makedirs(os.path.join(OUT, "frames"), exist_ok=True)
    cache = {}

    def side(k):
        if k not in cache:
            m = meta[k]
            c = Image.new("RGB", (W, vid_h))
            c.paste(gui_frame(os.path.join(SRC, f"gui_{m['i']:05d}.jpg"), (gw, vid_h)), (0, 0))
            c.paste(Image.open(os.path.join(SRC, f"hud_{m['i']:05d}.jpg")).convert("RGB").resize((hw, vid_h),
                                                                                                Image.LANCZOS),
                    (gw, 0))
            if len(cache) > 3:
                cache.pop(min(cache))
            cache[k] = c
        return cache[k]

    n = int(total * FPS) + FPS
    k = 0
    poster_j = None
    for j in range(n):
        t = min(j / FPS, total)
        while k + 1 < len(meta) and out_t[k + 1] <= t:
            k += 1
        a = side(k)                 # no cross-fade: the GUI camera moves between captures, so blends ghost
        frame = Image.new("RGB", (W, H), (12, 12, 16))
        frame.paste(a, (0, 0))
        d = ImageDraw.Draw(frame)
        m = meta[k]
        d.text((24, vid_h + 14), CAPTION.get(m["stage"], ""), font=bold if m["stage"] == "done" else font,
               fill=(235, 235, 235))
        d.text((W - 24, vid_h + 20), f"t = {m['t'] or 0:5.0f} s   \u00d7{SPEED.get(m['stage'], 6)}", font=small,
               fill=(150, 150, 160), anchor="ra")
        d.text((16, 12), "southpole  \u00b7  Gazebo + PX4  \u00b7  rover + moonfall hopper  \u00b7  g = 1.62 m/s\u00b2",
               font=small, fill=(200, 200, 200))
        frame.save(os.path.join(OUT, "frames", f"f_{j:05d}.png"))
        if poster_j is None and m["stage"] == "survey" and "6 of" in (m.get("note") or ""):
            poster_j = j
            poster = frame.convert("RGB")
            poster.resize((1280, round(poster.height * 1280 / poster.width) // 2 * 2), Image.LANCZOS).save(
                os.path.join(OUT, "moonbase_poster.jpg"), quality=85)
    mp4 = os.path.join(OUT, "moonbase_reel.mp4")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(FPS), "-i",
                    os.path.join(OUT, "frames", "f_%05d.png"), "-vf", "scale=1280:-2:flags=lanczos",
                    "-c:v", "libx264", "-preset", "slow", "-crf", "30", "-pix_fmt", "yuv420p",
                    "-movflags", "+faststart", mp4], check=True)
    gif = os.path.join(OUT, "moonbase_reel.gif")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", mp4, "-vf",
                    "fps=4,scale=480:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=48:stats_mode=diff[p];"
                    "[b][p]paletteuse=dither=none:diff_mode=rectangle", gif], check=True)
    print(f"{n} frames, {n / FPS:.1f} s, {W}x{H}")


if __name__ == "__main__":
    main()
