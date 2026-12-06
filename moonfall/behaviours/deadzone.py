#!/usr/bin/env python3
"""Measure the small-command response of one craft: body acceleration per normalized
setpoint, for a ladder of setpoint sizes on one FRD force axis (default z).

    deadzone.py [dreams|station] [x|y|z]

Each step holds +s for 2 s, then -s for 2 s (back near rest), and reports the
measured force m*dv/dt against the force the calibrated gain predicts.
"""
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node

from moonfall_common import CRAFT, GAIN_F, MASS, Px4Offboard, Truth, qconj, qrot

STEPS = (0.0025, 0.005, 0.01, 0.02, 0.04, 0.08)
HOLD = 2.0


def main():
    who = sys.argv[1] if len(sys.argv) > 1 else "dreams"
    ax = "xyz".index(sys.argv[2]) if len(sys.argv) > 2 else 2
    c = CRAFT[who]
    truth = Truth([c["model"]])
    rclpy.init()
    node = Node("moonfall_deadzone")
    px4 = Px4Offboard(node, c["ns"], c["sysid"])
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    def hold(f, dur):
        end = time.time() + dur
        while time.time() < end:
            px4.raw(f, (0, 0, 0))
            time.sleep(0.02)

    def body_v():
        s = truth.get(c["model"])
        return s["t"], qrot(qconj(s["q"]), s["v"])

    while truth.get(c["model"]) is None or px4.status is None:
        px4.raw((0, 0, 0), (0, 0, 0))
        time.sleep(0.05)
    hold((0, 0, 0), 1.0)
    for _ in range(20):
        if px4.armed and px4.offboard:
            break
        px4.arm_offboard()
        hold((0, 0, 0), 0.5)
    hold((0, 0, 0), 2.0)
    frd = np.array([1, -1, -1])[ax]
    print(f"axis {'xyz'[ax]} armed {px4.armed} offboard {px4.offboard}", flush=True)
    for s in STEPS:
        f = np.zeros(3)
        f[ax] = s
        t0, v0 = body_v()
        hold(f, HOLD)
        t1, v1 = body_v()
        hold(-f, HOLD)
        hold((0, 0, 0), 0.5)
        measured = MASS * (v1[ax] - v0[ax]) / (t1 - t0) * frd
        print(f"setpoint {s:.4f}  predicted {s * GAIN_F[ax]:.4f} N  measured {measured:+.4f} N", flush=True)
    px4.disarm()
    hold((0, 0, 0), 0.5)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
