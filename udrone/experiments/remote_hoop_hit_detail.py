#!/usr/bin/env python3
"""Detail the two ring-hit episodes and correlate clearance with θ / punch-go."""
from __future__ import annotations
import csv
import glob
import json
import math
import os
import re
import sys

ROOT = sys.argv[1] if len(sys.argv) > 1 else "/root/log/coral_hoop_cem_v2_20261129"
HOOP = (6.0, 0.0, -4.626)
OUTER, TUBE_R, HULL_R = 0.545, 0.045, 0.1016
KEYS = ["hoop_cruise_mps", "gate_standoff_m", "approach_standoff_m", "search_mps",
        "view_stand_m", "punch_mps", "lost_s"]


def clearance(pos):
    along = pos[0] - HOOP[0]
    rad = math.hypot(pos[1] - HOOP[1], pos[2] - HOOP[2])
    return math.hypot(along, rad - OUTER) - TUBE_R - HULL_R, along, rad


def traj_rows(path):
    with open(path) as f:
        r = csv.DictReader(f)
        rows = list(r)
    # pick xyz columns
    cols = rows[0].keys() if rows else []
    for a, b, c in (("x", "y", "z"), ("east", "north", "up"), ("pos_x", "pos_y", "pos_z")):
        if a in cols and b in cols and c in cols:
            return [(float(row[a]), float(row[b]), float(row[c]), row) for row in rows]
    return []


def nearest(path):
    best = None
    series = []
    for x, y, z, row in traj_rows(path):
        clr, along, rad = clearance((x, y, z))
        if abs(along) > 1.2:
            continue
        series.append((along, rad, clr, y - HOOP[1], z - HOOP[2]))
        if best is None or clr < best[0]:
            best = (clr, along, rad, x, y, z, row)
    return best, series


# ---- per-hit episode ----
for ep in ["candidate_05/ic_03", "candidate_06/ic_03", "candidate_02/ic_01", "candidate_06/ic_01"]:
    base = os.path.join(ROOT, ep)
    print(f"\n===== {ep}")
    v = json.load(open(os.path.join(base, "hoop_verdict.json")))
    print("verdict", {k: v.get(k) for k in
                      ("pass", "real_miss_m", "exit_miss_m", "reacquire_n", "stage",
                       "plane_radial", "plane_s", "beyond_s") if k in v or True})
    print("verdict raw keys sample", {k: v[k] for k in list(v)[:12]})
    cand = ep.split("/")[0]
    th = json.load(open(os.path.join(ROOT, f"{cand}_theta.json")))
    print("theta", {k: round(th[k], 3) for k in KEYS})
    for tpath in glob.glob(os.path.join(base, "runs", "*", "traj.csv")):
        best, series = nearest(tpath)
        if not best:
            continue
        print(f"traj {os.path.basename(os.path.dirname(tpath))} min_clr={best[0]:.3f} "
              f"along={best[1]:.3f} rad={best[2]:.3f} xyz=({best[3]:.3f},{best[4]:.3f},{best[5]:.3f})")
        # samples within 0.4 m of the plane, ordered by along
        near = sorted([s for s in series if abs(s[0]) < 0.4], key=lambda s: s[0])
        print("  along   y_off   z_off    rad    clr")
        for along, rad, clr, yoff, zoff in near[::max(1, len(near)//12)][:14]:
            print(f"  {along:+.3f}  {yoff:+.3f}  {zoff:+.3f}  {rad:.3f}  {clr:+.3f}")


# ---- punch-go / abort from coral_hoop.log correlated by time ----
log = open("/tmp/coral_hoop.log", errors="replace").read() if os.path.isfile("/tmp/coral_hoop.log") else ""
if not log:
    # try host-copied or container path via env
    for p in ["/root/log/coral_hoop.log", "/tmp/coral_hoop.log"]:
        if os.path.isfile(p):
            log = open(p, errors="replace").read()
            break
print("\n===== punch events in coral_hoop.log")
for pat in ("HOOP_PUNCH ", "HOOP_PUNCH_GO", "HOOP_PUNCH_ABORT", "HOOP_PUNCH_REALIGN", "HOOP_GOAROUND"):
    print(f"{pat}: {len(re.findall(pat, log))}")
# last few GO lines with context
gos = [(m.start(), m.group(0)) for m in re.finditer(r"HOOP_PUNCH_GO[^\n]*", log)]
print(f"GO samples (last 8 of {len(gos)}):")
for start, line in gos[-8:]:
    print(" ", line[:200])


# ---- clearance vs punch_mps / real_miss across all eps ----
print("\n===== clearance vs punch_mps / real_miss")
rows = []
for ep in sorted(glob.glob(os.path.join(ROOT, "candidate_*", "ic_*"))):
    cand = ep.split("/")[-2]
    th = json.load(open(os.path.join(ROOT, f"{cand}_theta.json")))
    v = json.load(open(os.path.join(ep, "hoop_verdict.json")))
    best = None
    for tpath in glob.glob(os.path.join(ep, "runs", "*", "traj.csv")):
        b, _ = nearest(tpath)
        if b and (best is None or b[0] < best[0]):
            best = b
    if best is None:
        continue
    rows.append((best[0], th["punch_mps"], th["gate_standoff_m"], th["hoop_cruise_mps"],
                 v.get("real_miss_m"), best[2], ep.replace(ROOT + "/", "")))

rows.sort()
print(f"{'clr':7} {'punch':6} {'gate':5} {'cruise':6} {'rmiss':6} {'rad':5} ep")
for r in rows:
    print(f"{r[0]:+.3f}  {r[1]:.3f}  {r[2]:.2f}  {r[3]:.3f}  {str(r[4])[:6]:6}  {r[5]:.3f}  {r[6]}")

# crude correlations
def corr(xs, ys):
    n = len(xs)
    mx, my = sum(xs)/n, sum(ys)/n
    num = sum((x-mx)*(y-my) for x, y in zip(xs, ys))
    den = math.sqrt(sum((x-mx)**2 for x in xs) * sum((y-my)**2 for y in ys))
    return num / den if den else 0.0

clrs = [r[0] for r in rows]
print("corr(clr, punch_mps)", round(corr(clrs, [r[1] for r in rows]), 3))
print("corr(clr, gate)", round(corr(clrs, [r[2] for r in rows]), 3))
print("corr(clr, cruise)", round(corr(clrs, [r[3] for r in rows]), 3))
print("corr(clr, real_miss)", round(corr(clrs, [float(r[4] or 0) for r in rows]), 3))
print("corr(clr, rad_at_min)", round(corr(clrs, [r[5] for r in rows]), 3))
