#!/usr/bin/env python3
"""Compose the moonfall demo reel: Gazebo (left) beside the HUD (right), stage captions, time warp.

    compose.py FRAMES_DIR OUT_DIR "RESULT TEXT"
"""
import json
import os
import subprocess
import sys

from PIL import Image, ImageDraw, ImageFont

SRC, OUT, RESULT = sys.argv[1], sys.argv[2], sys.argv[3]
FPS = 20
W = 1920
SPEED = {"arm": 8, "seek": 8, "approach": 8, "handover": 4, "transfer": 4, "hold": 4,
         "match": 4, "close": 4, "docked": 2}
CAPTION = {
    "arm": "Chaser 10 m behind the station, which spins at +10\u00b0/s",
    "seek": "Chaser 10 m behind the station, which spins at +10\u00b0/s",
    "approach": "Approach: advance only on fresh sightings of the side tag",
    "handover": "Handover from the forward camera to the up camera",
    "transfer": "Transfer under the docking port",
    "hold": "Hold 1.5 m below the port",
    "match": "Match the station's spin",
    "close": "Close on the tag fix; the last 9 cm are dead-reckoned",
    "docked": "Docked: " + RESULT,
}
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"


def main():
    meta = [json.loads(line) for line in open(os.path.join(SRC, "meta.jsonl"))]
    meta = [m for m in meta if os.path.exists(os.path.join(SRC, f"hud_{m['i']:05d}.jpg"))]
    t0 = next(k for k, m in enumerate(meta) if m["stage"])
    meta = meta[t0:]
    # output time of each captured frame under the per-stage speed-up
    out_t, acc = [], 0.0
    for k, m in enumerate(meta):
        out_t.append(acc)
        if k + 1 < len(meta):
            acc += (meta[k + 1]["wall"] - m["wall"]) / SPEED.get(m["stage"], 4)
    total = out_t[-1]
    g0 = Image.open(os.path.join(SRC, f"gui_{meta[0]['i']:05d}.jpg"))
    h0 = Image.open(os.path.join(SRC, f"hud_{meta[0]['i']:05d}.jpg"))
    hw = round(h0.width * g0.height / h0.height)
    scale = W / (g0.width + hw)
    vid_h = round(g0.height * scale) // 2 * 2
    bar = 64
    H = vid_h + bar
    font, bold, small = ImageFont.truetype(FONT, 30), ImageFont.truetype(BOLD, 30), ImageFont.truetype(FONT, 22)
    os.makedirs(os.path.join(OUT, "frames"), exist_ok=True)
    cache = {}

    def side(k):
        if k not in cache:
            m = meta[k]
            g = Image.open(os.path.join(SRC, f"gui_{m['i']:05d}.jpg")).convert("RGB")
            h = Image.open(os.path.join(SRC, f"hud_{m['i']:05d}.jpg")).convert("RGB").resize((hw, g.height))
            c = Image.new("RGB", (g.width + hw, g.height))
            c.paste(g, (0, 0))
            c.paste(h, (g.width, 0))
            if len(cache) > 3:
                cache.pop(min(cache))
            cache[k] = c.resize((W, vid_h), Image.LANCZOS)
        return cache[k]

    n = int(total * FPS) + FPS
    k = 0
    for j in range(n):
        t = min(j / FPS, total)
        while k + 1 < len(meta) and out_t[k + 1] <= t:
            k += 1
        a = side(k)
        if k + 1 < len(meta) and out_t[k + 1] > out_t[k]:
            frac = (t - out_t[k]) / (out_t[k + 1] - out_t[k])
            if frac > 0.05:
                a = Image.blend(a, side(k + 1), frac)
        frame = Image.new("RGB", (W, H), (12, 12, 16))
        frame.paste(a, (0, 0))
        d = ImageDraw.Draw(frame)
        m = meta[k]
        speed = SPEED.get(m["stage"], 4)
        d.text((24, vid_h + 14), CAPTION.get(m["stage"], ""), font=bold if m["stage"] == "docked" else font,
               fill=(235, 235, 235))
        d.text((W - 24, vid_h + 20), f"t = {m['t'] or 0:5.0f} s   \u00d7{speed}", font=small,
               fill=(150, 150, 160), anchor="ra")
        d.text((16, 12), "moonfall-dreams  \u00b7  Gazebo + PX4  \u00b7  vision only", font=small,
               fill=(200, 200, 200))
        frame.save(os.path.join(OUT, "frames", f"f_{j:05d}.png"))
    mp4 = os.path.join(OUT, "moonfall_reel.mp4")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(FPS), "-i",
                    os.path.join(OUT, "frames", "f_%05d.png"), "-c:v", "libx264", "-preset", "slow",
                    "-crf", "24", "-pix_fmt", "yuv420p", "-movflags", "+faststart", mp4], check=True)
    gif = os.path.join(OUT, "moonfall_reel.gif")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", mp4, "-vf",
                    "fps=8,scale=720:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=96[p];"
                    "[b][p]paletteuse=dither=bayer:bayer_scale=4", gif], check=True)
    print(f"{n} frames, {n / FPS:.1f} s, {W}x{H}")


if __name__ == "__main__":
    main()
