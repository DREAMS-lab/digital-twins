#!/usr/bin/env python3
"""Pitch the chaser on Gazebo truth and compare PX4's attitude estimate with truth.

Finding (2026-12-06): a 28 deg pitch held on truth moved EKF yaw from -3 to
-30 deg while EKF pitch and roll stayed exact, and the yaw stayed 17 deg off
after levelling; yaw-only rotation is tracked. So the approach never pitches.

Holds position, then ramps the pitch to PITCH deg nose-down, holds, and back,
printing truth and EKF yaw/pitch once a second. usage: pitch_probe.py [PITCH] [EKF]
With EKF=1 the attitude loop closes on PX4's estimate instead of truth.
"""
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node

from moonfall_common import CRAFT, Px4Offboard, Truth, cw_force, qconj, qmul, qrot, qyaw
from moonfall_dock import Px4State, pd_wrench


def qpitch(theta):
    """Rotation about body +y; positive is nose-down."""
    return np.array([np.cos(theta / 2), 0.0, np.sin(theta / 2), 0.0])


def smooth(k):
    k = min(1.0, max(0.0, k))
    return k * k * (3 - 2 * k)


def ypr(q):
    w, x, y, z = q
    yaw = np.degrees(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    pitch = np.degrees(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)))
    roll = np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    return yaw, pitch, roll


class Probe(Node):
    def __init__(self, pitch, ekf):
        super().__init__("pitch_probe")
        self.truth = Truth([CRAFT["dreams"]["model"]])
        self.ch = Px4Offboard(self, CRAFT["dreams"]["ns"], CRAFT["dreams"]["sysid"])
        self.own = Px4State(self, CRAFT["dreams"]["ns"])
        self.pitch, self.ekf = np.radians(pitch), ekf
        self.t0 = self.p0 = None
        self.last_print = 0
        self.done = threading.Event()
        self.create_timer(0.02, self.tick)

    def tick(self):
        cs = self.truth.get("moonfall_dreams_1")
        if cs is None or self.ch.status is None or self.own.s is None:
            self.ch.raw((0, 0, 0), (0, 0, 0))
            return
        t = cs["t"]
        if self.t0 is None:
            self.t0, self.p0 = t, cs["p"].copy()
        el = t - self.t0
        if not (self.ch.armed and self.ch.offboard) and int(el * 2) != int((el - 0.02) * 2):
            self.ch.arm_offboard()
        k = smooth((el - 5) / 3) - smooth((el - 25) / 3)
        q_ref = qmul(qyaw(0.0), qpitch(self.pitch * k))
        if self.ekf:
            q, w_b = self.own.s["q"], self.own.s["w"]
        else:
            q, w_b = cs["q"], qrot(qconj(cs["q"]), cs["w"])
        # Position on truth either way.
        e_p, e_v = self.p0 - cs["p"], -cs["v"]
        f, tau = pd_wrench(e_p, e_v, q, w_b, q_ref, np.zeros(3), -cw_force(cs["p"], cs["v"]))
        self.ch.wrench(f, tau)
        if el - self.last_print >= 1.0:
            self.last_print = el
            ty, tp, tr = ypr(cs["q"])
            ey, ep, er = ypr(self.own.s["q"])
            print(f"t {el:5.1f} cmd pitch {np.degrees(self.pitch * k):5.1f} | truth y/p/r {ty:7.1f} {tp:6.1f} {tr:6.1f}"
                  f" | ekf y/p/r {ey:7.1f} {ep:6.1f} {er:6.1f} | pos err {np.linalg.norm(e_p):.3f}"
                  f" | armed {self.ch.armed}", flush=True)
        if el > 35:
            self.done.set()


def main():
    rclpy.init()
    p = Probe(float(sys.argv[1]) if len(sys.argv) > 1 else 25.0, len(sys.argv) > 2 and sys.argv[2] == "1")
    threading.Thread(target=rclpy.spin, args=(p,), daemon=True).start()
    p.done.wait(60)
    p.ch.disarm()
    time.sleep(0.5)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
