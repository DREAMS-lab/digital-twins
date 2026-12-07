"""Circle the Gazebo GUI camera round a point and grab the desktop at each step.

orbit_rec.py OUT_DIR [--test]
Env: CX CY CZ (centre), R (radius m), H (height above centre), DEG (sweep), N (frames), START (deg).
"""
import math
import os
import subprocess
import sys
import time

from PIL import ImageGrab

OUT = sys.argv[1]
TEST = "--test" in sys.argv
os.makedirs(OUT, exist_ok=True)
CX, CY, CZ = (float(os.environ.get(k, d)) for k, d in (("CX", "-4"), ("CY", "3"), ("CZ", "0")))
R = float(os.environ.get("R", "34"))
H = float(os.environ.get("H", "13"))
DEG = float(os.environ.get("DEG", "300"))
N = 3 if TEST else int(os.environ.get("N", "300"))
START = float(os.environ.get("START", "200"))


def look_at(px, py, pz, tx, ty, tz):
    dx, dy, dz = tx - px, ty - py, tz - pz
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(-dz, math.hypot(dx, dy))
    cy, sy, cp, sp = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    return cp * cy, -sp * sy, sp * cy, cp * sy  # w, x, y, z for roll = 0


def move(px, py, pz):
    w, x, y, z = look_at(px, py, pz, CX, CY, CZ + 1.0)
    req = (f"pose: {{position: {{x: {px:.3f}, y: {py:.3f}, z: {pz:.3f}}}, "
           f"orientation: {{w: {w:.5f}, x: {x:.5f}, y: {y:.5f}, z: {z:.5f}}}}}")
    subprocess.run(["gz", "service", "-s", "/gui/move_to/pose", "--reqtype", "gz.msgs.GUICamera",
                    "--reptype", "gz.msgs.Boolean", "--timeout", "2000", "--req", req],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)


for i in range(N):
    a = math.radians(START + DEG * i / max(N - 1, 1))
    move(CX + R * math.cos(a), CY + R * math.sin(a), CZ + H)
    time.sleep(0.25)
    ImageGrab.grab(xdisplay=":1").convert("RGB").save(os.path.join(OUT, f"f_{i:05d}.jpg"), quality=90)
print(N, "frames in", OUT)
