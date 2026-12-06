#!/usr/bin/env python3
"""Measure the small-command response of one craft: body acceleration per normalized
setpoint, for a ladder of setpoint sizes on one FRD axis (force x, y, z or yaw torque).

    deadzone.py [dreams|station] [x|y|z|yaw]

Each step holds +s for 2 s, then -s for 2 s (back near rest), and reports the
measured force (or torque) m*dv/dt (J*dw/dt) against what the calibrated gain predicts.
"""
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node

from moonfall_common import CRAFT, GAIN_F, GAIN_T, MASS, Px4Offboard, Truth, qconj, qrot

STEPS = (0.005, 0.01, 0.015, 0.02, 0.025, 0.03, 0.04, 0.08)
HOLD = 2.0
J_ZZ = 0.04


def main():
    who = sys.argv[1] if len(sys.argv) > 1 else "dreams"
    axis = sys.argv[2] if len(sys.argv) > 2 else "z"
    torque = axis == "yaw"
    ax = 2 if torque else "xyz".index(axis)
    c = CRAFT[who]
    truth = Truth([c["model"]])
    rclpy.init()
    node = Node("moonfall_deadzone")
    px4 = Px4Offboard(node, c["ns"], c["sysid"])
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    def hold(v, dur):
        end = time.time() + dur
        while time.time() < end:
            px4.raw((0, 0, 0), v) if torque else px4.raw(v, (0, 0, 0))
            time.sleep(0.02)

    def body_rate():
        s = truth.get(c["model"])
        if torque:
            return s["t"], qrot(qconj(s["q"]), s["w"])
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
    gain, inertia, unit = (GAIN_T[ax], J_ZZ, "N m") if torque else (GAIN_F[ax], MASS, "N")
    print(f"axis {axis} armed {px4.armed} offboard {px4.offboard}", flush=True)
    for s in STEPS:
        v = np.zeros(3)
        v[ax] = s
        t0, r0 = body_rate()
        hold(v, HOLD)
        t1, r1 = body_rate()
        hold(-v, HOLD)
        hold((0, 0, 0), 0.5)
        measured = inertia * (r1[ax] - r0[ax]) / (t1 - t0) * frd
        print(f"setpoint {s:.4f}  predicted {s * gain:.4f} {unit}  measured {measured:+.4f} {unit}", flush=True)
    px4.disarm()
    hold((0, 0, 0), 0.5)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
