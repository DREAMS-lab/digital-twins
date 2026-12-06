#!/usr/bin/env python3
"""Record a moonfall mission for the demo reel: Gazebo GUI frames, HUD frames, stage per frame.

    reel_rec.py RUN_LOG OUT_DIR [--hud-only-test]
"""
import json
import os
import subprocess
import sys
import threading
import time

import numpy as np
import rclpy
from PIL import Image, ImageGrab
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image as RosImage

LOG, OUT = sys.argv[1], sys.argv[2]
CROP = (0, 72, 1280, 822)
PERIOD = 0.4
WIDE = ("-5.0", "-4.8", "-1.1", "moonfall_dreams_1", "2.0", "0", "0.3")
MID = ("-1.7", "-2.3", "-0.75", "moonfall_station_0", "0", "0", "-0.75")
TIGHT = ("-0.75", "-1.05", "-0.25", "moonfall_station_0", "0", "0", "-0.25")
latest = {"hud": None}


def on_hud(m):
    a = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.width, -1)
    if m.encoding.startswith("bgr"):
        a = a[:, :, 2::-1]
    latest["hud"] = Image.fromarray(np.ascontiguousarray(a[:, :, :3]))


def last_row():
    try:
        with open(LOG, "rb") as f:
            f.seek(0, 2)
            f.seek(max(0, f.tell() - 4000))
            lines = f.read().decode(errors="ignore").strip().splitlines()
        return json.loads(lines[-1])
    except (OSError, ValueError, IndexError):
        return None


def camera(shot):
    subprocess.Popen(["bash", "/tmp/shot_cam.sh", *shot], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main():
    os.makedirs(OUT, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node("reel_rec")
    node.create_subscription(RosImage, "/dreams/hud/debug_image", on_hud, qos_profile_sensor_data)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    if "--hud-only-test" in sys.argv:
        time.sleep(3)
        latest["hud"].save(os.path.join(OUT, "hud_test.png"))
        ImageGrab.grab(xdisplay=":1").crop(CROP).save(os.path.join(OUT, "gui_test.png"))
        os._exit(0)
    while not os.path.exists(LOG):
        time.sleep(0.5)
    camera(WIDE)
    shot, i, docked_at = "wide", 0, None
    meta = open(os.path.join(OUT, "meta.jsonl"), "w")
    t0 = time.time()
    while True:
        tick = time.time()
        row = last_row() or {}
        stage = row.get("stage", "")
        if shot == "wide" and stage in ("hold", "match", "close"):
            camera(MID)
            shot = "mid"
        elif shot == "mid" and stage == "close" and (row.get("d") or 9) < 0.6:
            camera(TIGHT)
            shot = "tight"
        ImageGrab.grab(xdisplay=":1").crop(CROP).save(os.path.join(OUT, f"gui_{i:05d}.jpg"), quality=92)
        if latest["hud"] is not None:
            latest["hud"].save(os.path.join(OUT, f"hud_{i:05d}.jpg"), quality=92)
        meta.write(json.dumps({"i": i, "wall": round(tick - t0, 2), "t": row.get("t"), "stage": stage,
                               "d": row.get("d"), "rho": row.get("rho"), "shot": shot}) + "\n")
        meta.flush()
        i += 1
        if stage == "docked" and docked_at is None:
            docked_at = tick
        if (docked_at and tick - docked_at > 10) or tick - t0 > 900 or os.path.exists("/tmp/reel_stop"):
            break
        time.sleep(max(0.0, PERIOD - (time.time() - tick)))


if __name__ == "__main__":
    main()
    os._exit(0)
