#!/usr/bin/env python3
"""Measure N (N m) per unit of PX4's normalized thrust (torque) setpoint, per body axis.

Arms one craft in offboard thrust_and_torque and, for each FRD axis, pulses +s then
-s (so it ends near rest), reading the body-frame acceleration from ground truth.
A positive gain means the FRD sign convention holds (FLU y and z flipped).

usage: calibrate.py [station|dreams]
"""
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node

from moonfall_common import CRAFT, INERTIA, MASS, Px4Offboard, Truth, qconj, qrot

PULSE = 1.0
FORCE_S = 0.1
TORQUE_S = 0.05


def body_rates(truth, model):
    s = truth.get(model)
    qi = qconj(s["q"])
    return s["t"], qrot(qi, s["v"]), qrot(qi, s["w"])


def main():
    who = sys.argv[1] if len(sys.argv) > 1 else "dreams"
    c = CRAFT[who]
    truth = Truth([c["model"]])
    rclpy.init()
    node = Node("moonfall_calibrate")
    px4 = Px4Offboard(node, c["ns"], c["sysid"])
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    def hold(f, t, dur):
        end = time.time() + dur
        while time.time() < end:
            px4.raw(f, t)
            time.sleep(0.02)

    while truth.get(c["model"]) is None or px4.status is None:
        px4.raw((0, 0, 0), (0, 0, 0))
        time.sleep(0.05)
    hold((0, 0, 0), (0, 0, 0), 1.0)
    px4.arm_offboard()
    hold((0, 0, 0), (0, 0, 0), 2.0)
    print("armed", px4.armed, "offboard", px4.offboard, flush=True)

    result = {}
    for kind, s, scale in (("F", FORCE_S, MASS), ("T", TORQUE_S, None)):
        for ax in range(3):
            vec = np.zeros(3)
            vec[ax] = s
            f, t = (vec, np.zeros(3)) if kind == "F" else (np.zeros(3), vec)
            t0, v0, w0 = body_rates(truth, c["model"])
            hold(f, t, PULSE)
            t1, v1, w1 = body_rates(truth, c["model"])
            hold(-f, -t, PULSE)
            hold((0, 0, 0), (0, 0, 0), 1.0)
            frd = np.array([1, -1, -1])[ax]
            if kind == "F":
                gain = MASS * (v1[ax] - v0[ax]) / (t1 - t0) / s * frd
            else:
                gain = INERTIA[ax] * (w1[ax] - w0[ax]) / (t1 - t0) / s * frd
            result[f"{kind}{'xyz'[ax]}"] = round(float(gain), 3)
            print(f"{kind}{'xyz'[ax]} gain {gain:.3f} (dt {t1 - t0:.2f} s sim)", flush=True)
    px4.disarm()
    hold((0, 0, 0), (0, 0, 0), 0.5)
    print("GAIN_F", [result["Fx"], result["Fy"], result["Fz"]], "GAIN_T",
          [result["Tx"], result["Ty"], result["Tz"]], flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
