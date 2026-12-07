"""Crop orbit_rec.py frames to the 3D view, label them and encode the Locutus fly-around.

compose.py FRAMES_DIR OUT_DIR
Writes locutus_flyaround.mp4 (1280 wide, 30 s), locutus_flyaround.gif (480 wide, 2x speed, about 5 MB)
and locutus_poster.jpg.
"""
import glob
import os
import shutil
import subprocess
import sys

from PIL import Image, ImageDraw, ImageFont

FRAMES, OUT = sys.argv[1], sys.argv[2]
FPS = 10
CROP = (0, 152, 1012, 820)  # 3D view of a 1434x925 desktop: below the toolbars, above the play buttons
BAR = 40
LABEL = "locutus · Bishop fault scarp · Gazebo + PX4 · kestrel (x500 gimbal) + badger (Earth Rover)"


def font(size):
    for p in ("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "/usr/share/fonts/dejavu/DejaVuSans.ttf"):
        if os.path.exists(p):
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def main():
    files = sorted(glob.glob(os.path.join(FRAMES, "f_*.jpg")))
    tmp = os.path.join(OUT, "frames")
    shutil.rmtree(tmp, ignore_errors=True)
    os.makedirs(tmp)
    f = font(17)
    for j, p in enumerate(files):
        view = Image.open(p).convert("RGB").crop(CROP)
        frame = Image.new("RGB", (view.width, view.height + BAR), (12, 13, 16))
        frame.paste(view, (0, BAR))
        ImageDraw.Draw(frame).text((12, 10), LABEL, font=f, fill=(231, 228, 222))
        frame.save(os.path.join(tmp, f"f_{j:05d}.png"))
        if j == len(files) // 3:
            frame.resize((1280, round(frame.height * 1280 / frame.width) // 2 * 2), Image.LANCZOS).save(
                os.path.join(OUT, "locutus_poster.jpg"), quality=85)
    mp4 = os.path.join(OUT, "locutus_flyaround.mp4")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(FPS), "-i",
                    os.path.join(tmp, "f_%05d.png"), "-vf", "scale=1280:-2:flags=lanczos",
                    "-c:v", "libx264", "-preset", "slow", "-crf", "28", "-pix_fmt", "yuv420p",
                    "-movflags", "+faststart", mp4], check=True)
    gif = os.path.join(OUT, "locutus_flyaround.gif")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", mp4, "-vf",
                    "setpts=0.5*PTS,fps=4,scale=480:-1:flags=lanczos,split[a][b];"
                    "[a]palettegen=max_colors=64:stats_mode=diff[p];"
                    "[b][p]paletteuse=dither=none:diff_mode=rectangle", gif], check=True)
    shutil.rmtree(tmp)
    print(len(files), "frames,", len(files) / FPS, "s")


if __name__ == "__main__":
    main()
