#!/usr/bin/env python3
"""Rows of one hoop run's traj.csv near the ring, in the ring frame.

s is along the direction of travel (0 at the plane), y to its left, z up, all
from the ring centre. Only rows inside the last 1.5 m before the plane and
0.6 m after it are printed, so each punch attempt shows as one block.
Usage: remote_punch_trace.py <episode dir> [stride]
"""
import csv
import glob
import math
import os
import sys

C = (6.0, 0.0, -4.626)
ep = sys.argv[1]
stride = int(sys.argv[2]) if len(sys.argv) > 2 else 2
path = sorted(glob.glob(os.path.join(ep, "runs", "*hoop*", "traj.csv")))[-1]
rows = list(csv.DictReader(open(path)))
print(path, len(rows))


def f(r, k):
    try:
        return float(r[k])
    except (KeyError, ValueError, TypeError):
        return float("nan")


# Direction of travel: the side the hull spends the approach on.
xs = [f(r, "x") - C[0] for r in rows if abs(f(r, "x") - C[0]) < 4.0]
sgn = -1.0 if sum(1 for v in xs if v > 0) > len(xs) / 2 else 1.0
n = 0
prev_t = None
for r in rows:
    t = f(r, "sim_t")
    s = sgn * (f(r, "x") - C[0])
    y = sgn * (f(r, "y") - C[1])
    z = f(r, "z") - C[2]
    if not (-1.5 <= s <= 0.6) or math.hypot(y, z) > 1.0:
        continue
    if prev_t is not None and t - prev_t > 1.0:
        print("   ---")
    prev_t = t
    n += 1
    if n % stride:
        continue
    va, vl = sgn * f(r, "vx"), sgn * f(r, "vy")
    yaw = math.degrees(math.atan2(math.sin(f(r, "yaw") - (0.0 if sgn > 0 else math.pi)),
                                  math.cos(f(r, "yaw") - (0.0 if sgn > 0 else math.pi))))
    ds = sgn * (f(r, "x_des") - C[0])
    print(f"t={t:7.2f} s={s:+.2f} y={y:+.2f} z={z:+.2f} rad={math.hypot(y, z):.2f} "
          f"v=({va:+.2f},{vl:+.2f},{f(r,'vz'):+.2f}) yaw_off={yaw:+4.0f} pitch={math.degrees(f(r,'pitch')):+4.0f} "
          f"des_s={ds:+.2f} thrust={f(r,'thrust'):+.2f}")
