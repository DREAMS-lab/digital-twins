#!/usr/bin/env python3
"""Record a south pole moonbase mission for the demo reel: Gazebo GUI frames, HUD frames, stage per frame.

    reel_rec.py OUT_DIR [--test]

Run in the twin while a mission flies (reel_run.sh starts one through the supervisor).
The GUI camera is driven per stage with cam.sh; the HUD comes straight from /lunar/hud/image.
"""
import json
import os
import re
import subprocess
import sys
import threading
import time

import numpy as np
import rclpy
from PIL import Image, ImageGrab
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image as RosImage
from std_msgs.msg import String

OUT = sys.argv[1]
PERIOD = 0.4
TOOLBAR = 48                     # the GUI's orange title bar, cropped off
CAM = os.path.join(os.path.dirname(os.path.abspath(__file__)), "cam.sh")
ROVER, HOPPER = "lunar_rover_0", "moonfall_hopper_1"
# stage -> GUI camera shot (cam.sh arguments)
OPENING = ("pose", "-60", "-80", "60", "0", "0.45", "0.9")
SHOTS = {
    "takeoff": ("follow", ROVER, "-9", "5", "4", "0", "0", "1.5"),
    "transit": ("follow", HOPPER, "-16", "0", "5", "0", "0", "0"),
    "survey": ("follow", HOPPER, "-14", "0", "4", "0", "0", "-2"),
    "return": ("follow", HOPPER, "-14", "0", "6", "0", "0", "0"),
    "land": ("follow", ROVER, "-9", "6", "5", "0", "0", "1"),
    "done": OPENING,
}
latest = {"hud": None, "state": {}}


def on_hud(m):
    a = np.frombuffer(bytes(m.data), dtype=np.uint8).reshape(m.height, m.width, 3)
    latest["hud"] = Image.fromarray(a.copy())


def on_state(m):
    try:
        latest["state"] = json.loads(m.data)
    except ValueError:
        pass


def gz_window():
    """(x0, y0, x1, y1) of the Gazebo 3D view on the desktop, below its toolbar."""
    out = subprocess.run(["xwininfo", "-display", ":1", "-name", "Gazebo Sim"], capture_output=True, text=True).stdout
    v = {k: int(re.search(rf"{k}:\s+(-?\d+)", out).group(1))
         for k in ("Absolute upper-left X", "Absolute upper-left Y", "Width", "Height")}
    x, y = v["Absolute upper-left X"], v["Absolute upper-left Y"]
    return x, y + TOOLBAR, x + v["Width"], y + v["Height"]


def camera(shot):
    subprocess.Popen(["bash", CAM, *shot], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main():
    os.makedirs(OUT, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node("reel_rec")
    node.create_subscription(RosImage, "/lunar/hud/image", on_hud, qos_profile_sensor_data)
    node.create_subscription(String, "/lunar/mission/state", on_state, 10)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    if "--test" in sys.argv:
        time.sleep(3)
        latest["hud"].save(os.path.join(OUT, "hud_test.png"))
        ImageGrab.grab(xdisplay=":1").crop(gz_window()).save(os.path.join(OUT, "gui_test.png"))
        os._exit(0)
    t_start = time.time()
    while not latest["state"]:                    # the mission starts after the twin's reset
        if time.time() - t_start > 300:
            sys.exit("no /lunar/mission/state in 300 s")
        time.sleep(0.5)
    camera(OPENING)
    time.sleep(1.0)
    shot, i, done_at, box, t_box = "opening", 0, None, gz_window(), time.time()
    meta = open(os.path.join(OUT, "meta.jsonl"), "w")
    t0 = time.time()
    while True:
        tick = time.time()
        row = latest["state"]
        stage = row.get("stage", "")
        want = "opening" if tick - t0 < 6 and stage == "takeoff" else stage
        if want != shot and want in SHOTS:
            camera(SHOTS[want])
            shot = want
        if tick - t_box > 5:
            box, t_box = gz_window(), tick
        ImageGrab.grab(xdisplay=":1").crop(box).save(os.path.join(OUT, f"gui_{i:05d}.jpg"), quality=92)
        if latest["hud"] is not None:
            latest["hud"].save(os.path.join(OUT, f"hud_{i:05d}.jpg"), quality=92)
        meta.write(json.dumps({"i": i, "wall": round(tick - t0, 2), "t": row.get("t"), "stage": stage,
                               "note": row.get("note"), "shot": shot,
                               "rover_to_apron_m": row.get("rover_to_apron_m")}) + "\n")
        meta.flush()
        i += 1
        if stage == "done" and done_at is None:
            done_at = tick
        if (done_at and tick - done_at > 10) or tick - t0 > 900 or os.path.exists("/tmp/reel_stop"):
            break
        time.sleep(max(0.0, PERIOD - (time.time() - tick)))


if __name__ == "__main__":
    main()
    os._exit(0)
