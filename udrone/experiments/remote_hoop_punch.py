#!/usr/bin/env python3
"""Per punch: entry state, target error, and lateral drift up to the ring plane.

A punch is the span where the setpoint is frozen ~1.2 m past the ring plane
(run_hoop._enter_through). Offsets are metres from the true ring centre
(6, 0, -4.626): y north, z up. s is along the direction of travel, 0 at the
plane. Read-only. Usage: remote_hoop_punch.py <root> [contact.json label]
"""
import csv
import json
import math
import os
import statistics
import sys

C = (6.0, 0.0, -4.626)
ROOT = sys.argv[1]
LABEL = sys.argv[2] if len(sys.argv) > 2 else None
touched = {}
if LABEL:
    for e in json.load(open("/tmp/hoop_contact.json")).get(LABEL, []):
        touched[e["ep"]] = e["events"]

F = ("sim_t", "x", "y", "z", "vx", "vy", "vz", "pitch", "yaw", "x_des", "y_des", "z_des", "vx_des", "vy_des", "fy", "fz", "fx")


def rows_of(path):
    out = []
    with open(path) as fh:
        for r in csv.DictReader(fh):
            try:
                out.append({k: float(r[k]) for k in F})
            except (KeyError, ValueError):
                continue
    return out


def punches(rows):
    """Spans where the setpoint sits 1.0-1.4 m past the plane on the far side and stays put."""
    spans, cur = [], None
    for i, r in enumerate(rows):
        dx = r["x_des"] - C[0]
        hull = r["x"] - C[0]
        far = 1.0 <= abs(dx) <= 1.45 and abs(r["y_des"]) < 0.6 and abs(r["z_des"] - C[2]) < 0.6
        same = cur is not None and abs(r["x_des"] - rows[cur[0]]["x_des"]) < 1e-3 and abs(r["y_des"] - rows[cur[0]]["y_des"]) < 1e-3
        if far and (same or cur is None) and (cur is not None or (dx * hull < 0 and abs(hull) < 2.6)):
            if cur is None:
                cur = [i, i]
            cur[1] = i
        else:
            if cur is not None and cur[1] - cur[0] >= 4:
                spans.append(tuple(cur))
            cur = None
    if cur is not None and cur[1] - cur[0] >= 4:
        spans.append(tuple(cur))
    return spans


stats = {"clean": [], "touch": []}
for d, sub, files in sorted(os.walk(ROOT)):
    if "traj.csv" not in files or "_hoop_" not in os.path.basename(d):
        continue
    ep = os.path.relpath(os.path.dirname(os.path.dirname(d)), ROOT)
    if not os.path.exists(os.path.join(ROOT, ep, "summary.json")):
        continue
    rows = rows_of(os.path.join(d, "traj.csv"))
    sp = punches(rows)
    tag = "touch" if touched.get(ep) else "clean"
    print(f"{ep} [{tag}] punches={len(sp)}")
    for n, (i0, i1) in enumerate(sp):
        a = rows[i0]
        dirn = 1.0 if a["x_des"] > C[0] else -1.0
        s0 = dirn * (a["x"] - C[0])
        y0, z0 = a["y"] - C[1], a["z"] - C[2]
        ty, tz = a["y_des"] - C[1], a["z_des"] - C[2]
        yaw_ax = 0.0 if dirn > 0 else math.pi
        dyaw = math.degrees((a["yaw"] - yaw_ax + math.pi) % (2 * math.pi) - math.pi)
        # nose reaches the plane when the centre is 0.20 m short of it
        j = None
        vmax = 0.0
        for k in range(i0, i1 + 1):
            r = rows[k]
            vmax = max(vmax, abs(r["vx"]))
            if dirn * (r["x"] - C[0]) >= -0.20:
                j = k
                break
        end = rows[i1]
        s_end = dirn * (end["x"] - C[0])
        line = (f"   #{n} t={a['sim_t']:.1f} s0={s0:+.2f} off0=({y0:+.2f},{z0:+.2f}) vlat0=({a['vy']:+.2f},{a['vz']:+.2f})"
                f" vs0={dirn * a['vx']:+.2f} yaw0={dyaw:+.0f} target_off=({ty:+.2f},{tz:+.2f})")
        if j is not None:
            b = rows[j]
            y1, z1 = b["y"] - C[1], b["z"] - C[2]
            line += (f" | at nose-plane dt={b['sim_t'] - a['sim_t']:.1f}s off=({y1:+.2f},{z1:+.2f}) rad={math.hypot(y1, z1):.2f}"
                     f" v={abs(b['vx']):.2f} vlat=({b['vy']:+.2f},{b['vz']:+.2f}) pitch={math.degrees(b['pitch']):+.0f}")
            if n == len(sp) - 1 or True:
                stats[tag].append({
                    "rad0": math.hypot(y0, z0), "rad1": math.hypot(y1, z1), "dy": abs(y1) - abs(y0),
                    "target": math.hypot(ty, tz), "ty": abs(ty), "vlat0": abs(a["vy"]), "v": abs(b["vx"]),
                    "s0": s0, "first": n == 0,
                })
        else:
            line += f" | left before the plane at s={s_end:+.2f} after {end['sim_t'] - a['sim_t']:.1f}s"
        print(line)


def med(xs):
    return statistics.median(xs) if xs else float("nan")


print("\nPunches that reached the plane (episode clean vs touched):")
for tag in ("clean", "touch"):
    s = stats[tag]
    print(f"  {tag:5s} n={len(s)}  entry radial {med([p['rad0'] for p in s]):.2f}  target lateral error {med([p['ty'] for p in s]):.2f}"
          f"  target error (3D) {med([p['target'] for p in s]):.2f}  entry |v_y| {med([p['vlat0'] for p in s]):.2f}"
          f"  radial at nose-plane {med([p['rad1'] for p in s]):.2f}  speed there {med([p['v'] for p in s]):.2f}"
          f"  entry s {med([p['s0'] for p in s]):+.2f}")
