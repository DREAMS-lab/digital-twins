#!/usr/bin/env python3
"""Save the HUD image and a Gazebo GUI screenshot once a second, named by sim time.

    record_frames.py OUT_DIR SECONDS

Frames go to OUT_DIR/hud_<sim_t>.png and OUT_DIR/gz_<sim_t>.png; sim time is the
station's truth stamp, the same clock as the "sim_t" column of moonfall_dock logs.
"""
import os
import sys
import time

import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image as RosImage

from moonfall_common import Truth


def main():
    out, seconds = sys.argv[1], float(sys.argv[2])
    os.makedirs(out, exist_ok=True)
    from PIL import ImageGrab
    rclpy.init()
    node = Node("record_frames")
    last = {}
    node.create_subscription(RosImage, "/dreams/hud/debug_image", lambda m: last.update(hud=m), 2)
    truth = Truth(["moonfall_station_0"])
    t_end = time.time() + seconds
    next_t = time.time()
    while time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.05)
        if time.time() < next_t:
            continue
        next_t += 1.0
        s = truth.get("moonfall_station_0")
        if s is None:
            continue
        stamp = f"{s['t']:08.2f}"
        m = last.get("hud")
        if m is not None:
            img = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, 3)
            cv2.imwrite(f"{out}/hud_{stamp}.png", img)
        try:
            ImageGrab.grab(xdisplay=":1").save(f"{out}/gz_{stamp}.png")
        except Exception as e:  # the desktop may be busy while the GUI restarts
            print("grab failed", e, flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
