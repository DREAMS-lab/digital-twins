#!/usr/bin/env python3
"""Scan hoop CEM episodes for ring hits during punch-through.

Looks at HOOP_VERDICT fields, punch abort/reacquire lines in run logs, and
the closest approach of the hull to the authored tube during the through
phase (from traj.csv when present).
"""
from __future__ import annotations
import glob
import json
import math
import os
import re
import sys

ROOT = sys.argv[1] if len(sys.argv) > 1 else "/root/log/coral_hoop_cem_v2_20261129"
HOOP = (6.0, 0.0, -4.626)
AXIS = (1.0, 0.0, 0.0)
INNER = 0.40
OUTER = 0.545          # RING_OUTER_M / 2
TUBE_R = 0.045
HULL_R = 0.1016        # 8" WTE / 2


def radial(pos):
    d = (pos[0] - HOOP[0], pos[1] - HOOP[1], pos[2] - HOOP[2])
    along = d[0] * AXIS[0] + d[1] * AXIS[1] + d[2] * AXIS[2]
    rad = math.sqrt(max(0.0, d[0] ** 2 + d[1] ** 2 + d[2] ** 2 - along * along))
    return along, rad


def tube_clearance(pos):
    """Positive = clear of the tube surface; negative = penetrating the tube."""
    along, rad = radial(pos)
    # Distance from hull centre to tube centreline circle (approx in plane).
    # Tube centreline at OUTER radius in the ring plane.
    # Clearance to tube surface ≈ |rad - OUTER| - TUBE_R - HULL_R when |along| small,
    # else also account for along.
    # Simpler: distance to the ring torus centreline, minus tube+hull radii.
    # Torus centreline: circle of radius OUTER in plane.
    # Point to circle: sqrt(along^2 + (rad - OUTER)^2)
    dist = math.hypot(along, rad - OUTER)
    return dist - TUBE_R - HULL_R, along, rad


def scan_traj(path):
    if not os.path.isfile(path):
        return None
    best = None  # min clearance near the plane
    near = []
    with open(path) as f:
        header = f.readline().strip().split(",")
        try:
            ix = header.index("x")
            iy = header.index("y")
            iz = header.index("z")
        except ValueError:
            # try east/north/up or pos_*
            cols = {c: i for i, c in enumerate(header)}
            for a, b, c in (("east", "north", "up"), ("x", "y", "z"),
                            ("pos_x", "pos_y", "pos_z"), ("e", "n", "u")):
                if a in cols and b in cols and c in cols:
                    ix, iy, iz = cols[a], cols[b], cols[c]
                    break
            else:
                return {"error": "no xyz", "header": header[:12]}
        for line in f:
            parts = line.strip().split(",")
            if len(parts) <= max(ix, iy, iz):
                continue
            try:
                pos = (float(parts[ix]), float(parts[iy]), float(parts[iz]))
            except ValueError:
                continue
            clr, along, rad = tube_clearance(pos)
            if abs(along) > 1.5:
                continue
            if best is None or clr < best[0]:
                best = (clr, along, rad, pos)
            if clr < 0.05:
                near.append((clr, along, rad))
    if best is None:
        return None
    return {
        "min_clear_m": round(best[0], 3),
        "at_along_m": round(best[1], 3),
        "at_rad_m": round(best[2], 3),
        "at_xyz": [round(v, 3) for v in best[3]],
        "n_near_tube": len(near),
        "hit": best[0] < 0.0,
    }


def log_text(ep):
    chunks = []
    for p in glob.glob(os.path.join(ep, "runs", "*", "*")):
        if os.path.isfile(p) and (p.endswith(".log") or "events" in p or p.endswith(".txt")):
            try:
                chunks.append(open(p, errors="replace").read())
            except OSError:
                pass
    # also coral_hoop.log is global; skip
    for p in glob.glob(os.path.join(ep, "**", "*"), recursive=True):
        if not os.path.isfile(p):
            continue
        if os.path.getsize(p) > 2_000_000:
            continue
        try:
            t = open(p, errors="replace").read()
        except OSError:
            continue
        if "HOOP_PUNCH" in t or "HOOP_PUNCH_ABORT" in t or "HOOP_PARAMS" in t:
            chunks.append(t)
    return "\n".join(chunks)


rows = []
punches = aborts = hits = passes = 0
for ep in sorted(glob.glob(os.path.join(ROOT, "candidate_*", "ic_*"))):
    s_path = os.path.join(ep, "summary.json")
    if not os.path.isfile(s_path):
        continue
    s = json.load(open(s_path))
    v = s.get("hoop_verdict") or {}
    if os.path.isfile(os.path.join(ep, "hoop_verdict.json")):
        v = json.load(open(os.path.join(ep, "hoop_verdict.json")))
    trajs = glob.glob(os.path.join(ep, "runs", "*", "traj.csv"))
    traj_info = None
    for t in trajs:
        info = scan_traj(t)
        if info and "min_clear_m" in info:
            if traj_info is None or info["min_clear_m"] < traj_info["min_clear_m"]:
                traj_info = info
    text = log_text(ep)
    n_punch = len(re.findall(r"HOOP_PUNCH ", text))
    n_abort = len(re.findall(r"HOOP_PUNCH_ABORT", text))
    n_go = len(re.findall(r"HOOP_GOAROUND", text))
    n_reacq = len(re.findall(r"HOOP_REACQUIRE", text))
    passed = bool(s.get("hoop_pass") or v.get("pass"))
    hit = bool(traj_info and traj_info.get("hit"))
    punches += n_punch
    aborts += n_abort
    hits += int(hit)
    passes += int(passed)
    rows.append({
        "ep": ep.replace(ROOT + "/", ""),
        "pass": passed,
        "sim_s": s.get("hoop_sim_s"),
        "real_miss": v.get("real_miss_m"),
        "exit_miss": v.get("exit_miss_m"),
        "reacq": v.get("reacquire_n"),
        "stage": v.get("stage"),
        "n_punch": n_punch,
        "n_abort": n_abort,
        "n_goaround": n_go,
        "n_reacq_log": n_reacq,
        "traj": traj_info,
        "theta_file": os.path.join(os.path.dirname(ep), "..",  # noqa
                                  ) ,
    })

# print compact table sorted by clearance
def key(r):
    t = r["traj"] or {}
    return (t.get("min_clear_m") if t and "min_clear_m" in t else 9.0, r["ep"])

print(f"ROOT {ROOT}")
print(f"episodes {len(rows)} passes {passes} traj_hits {hits} punch_lines {punches} abort_lines {aborts}")
print(f"{'ep':40} {'pass':4} {'sim':6} {'rmiss':6} {'emiss':6} {'reacq':5} "
      f"{'abort':5} {'clr':7} {'along':6} {'rad':5} hit")
for r in sorted(rows, key=key)[:40]:
    t = r["traj"] or {}
    print(f"{r['ep']:40} {str(r['pass']):4} {str(r['sim_s'])[:6]:6} "
          f"{str(r['real_miss'])[:6]:6} {str(r['exit_miss'])[:6]:6} "
          f"{str(r['reacq']):5} {str(r['n_abort']):5} "
          f"{str(t.get('min_clear_m'))[:7]:7} {str(t.get('at_along_m'))[:6]:6} "
          f"{str(t.get('at_rad_m'))[:5]:5} {t.get('hit')}")

# distribution of clearance
clrs = [r["traj"]["min_clear_m"] for r in rows if r["traj"] and "min_clear_m" in r["traj"]]
if clrs:
    clrs.sort()
    print(f"clearance_m n={len(clrs)} min={clrs[0]} p25={clrs[len(clrs)//4]} "
          f"med={clrs[len(clrs)//2]} p75={clrs[3*len(clrs)//4]} max={clrs[-1]} "
          f"neg={sum(1 for c in clrs if c < 0)} lt5cm={sum(1 for c in clrs if c < 0.05)}")

# abort rate
print(f"episodes_with_abort {sum(1 for r in rows if r['n_abort'])} "
      f"with_goaround {sum(1 for r in rows if r['n_goaround'])} "
      f"with_reacq {sum(1 for r in rows if (r['reacq'] or 0) > 0)}")
