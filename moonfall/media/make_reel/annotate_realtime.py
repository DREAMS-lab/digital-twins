"""Annotate the real-time moonfall screencast: stage captions, a title line and pane labels.

annotate.py IN.mp4 OUT.mp4
Stage times are video seconds read off the HUD's "stage" line.
"""
import os
import subprocess
import sys
import tempfile

IN, OUT = sys.argv[1], sys.argv[2]
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
BAR = 64

TITLE = "moonfall · real time (1x) · chat: “execute interstellar mission” · vision guidance, station spinning +10 deg/s"
STAGES = [
    (0, 86, "Approach: cameras only; advance only on fresh sightings of the side tag (10 m to 1.8 m)"),
    (86, 98, "Handover: forward camera to up camera, slide in under the station"),
    (98, 106, "Hold: 1.5 m below the port"),
    (106, 122, "Match: spin rate and yaw matched to the station"),
    (122, 158, "Close: along the spin axis on the up camera (AprilTags 10-13)"),
    (158, 999, "Docked: latched inside 10 cm / 30 deg"),
]
LABELS = [  # (x, y) on the 1856x960 source
    (12, 820, "Gazebo: station + moonfall"),
    (745, 540, "camera HUD (rqt)"),
    (1560, 3, "DeepGIS chat panel"),
]

tmp = tempfile.mkdtemp()


def tf(text):
    p = os.path.join(tmp, f"t{len(os.listdir(tmp))}.txt")
    with open(p, "w") as f:
        f.write(text)
    return p


parts = [f"pad=iw:ih+{BAR}:0:0:color=0x0c0d10"]
for x, y, text in LABELS:
    parts.append(f"drawtext=fontfile={FONT}:textfile={tf(text)}:x={x}:y={y}:fontsize=22:fontcolor=0xf0b429:"
                 "box=1:boxcolor=0x0c0d10@0.75:boxborderw=6")
parts.append(f"drawtext=fontfile={FONT}:textfile={tf(TITLE)}:x=14:y=h-{BAR}+8:fontsize=18:fontcolor=0xa8a49c")
for a, b, text in STAGES:
    parts.append(f"drawtext=fontfile={BOLD}:textfile={tf(text)}:x=14:y=h-{BAR}+32:fontsize=24:"
                 f"fontcolor=0xe7e4de:enable='between(t,{a},{b})'")
parts.append("drawtext=fontfile=" + FONT + ":text='t = %{eif\\:t\\:d} s':x=w-tw-14:y=h-" + str(BAR) +
             "+34:fontsize=22:fontcolor=0xa8a49c")
parts.append("scale=1280:-2:flags=lanczos")
script = os.path.join(tmp, "filter.txt")
with open(script, "w") as f:
    f.write(",\n".join(parts))
subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", IN, "-an", "-filter_script:v", script,
                "-c:v", "libx264", "-preset", "slow", "-crf", "30", "-r", "15", "-pix_fmt", "yuv420p",
                "-movflags", "+faststart", OUT], check=True)
print("wrote", OUT)
