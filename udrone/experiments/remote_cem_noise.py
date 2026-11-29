#!/usr/bin/env python3
"""Was CEM gen-0 ranking driven by theta or by boat phase / RTF noise?"""
import csv
import json
import math
from pathlib import Path

CEM = Path("/root/log/coral_cem_full_g0_20261128")
PILOT = Path("/root/log/coral_pilot_full_20261128")


def load_states(d):
    p = d / "states.csv"
    if not p.exists():
        return None, []
    with open(p, newline="") as f:
        r = csv.DictReader(f)
        return r.fieldnames, list(r)


def fnum(row, *names):
    for n in names:
        if n in row and row[n] not in ("", None):
            try:
                return float(row[n])
            except ValueError:
                pass
    return None


first = True
for d in sorted(CEM.glob("candidate_??")):
    if not d.is_dir():
        continue
    hdr, rows = load_states(d)
    if first and hdr:
        print("states.csv header:", hdr)
        first = False
    s = json.loads((d / "summary.json").read_text())
    steps = {x.get("type"): x for x in s.get("steps") or []}
    rdv = steps.get("rendezvous") or {}
    if not rows:
        print(d.name, "no states")
        continue
    t_wall = [fnum(r, "t_wall", "wall", "t") for r in rows]
    t_sim = [fnum(r, "sim_t", "t_sim", "sim_time") for r in rows]
    bx = [fnum(r, "boat_x", "boat_e", "boat_east") for r in rows]
    by = [fnum(r, "boat_y", "boat_n", "boat_north") for r in rows]
    ax = [fnum(r, "auv_x", "auv_e", "auv_east") for r in rows]
    ay = [fnum(r, "auv_y", "auv_n", "auv_north") for r in rows]
    dist = [
        math.hypot(b1 - a1, b2 - a2) if None not in (b1, b2, a1, a2) else None
        for b1, b2, a1, a2 in zip(bx, by, ax, ay)
    ]
    dvals = [x for x in dist if x is not None]
    sim_span = (t_sim[-1] - t_sim[0]) if t_sim[0] is not None and t_sim[-1] is not None else None
    wall_span = (t_wall[-1] - t_wall[0]) if t_wall[0] is not None and t_wall[-1] is not None else None
    rtf = sim_span / wall_span if sim_span and wall_span else None
    print(
        f"{d.name}: mission_s={s.get('mission_s')} rdv_wall_s={rdv.get('wall_s')} rows={len(rows)} "
        f"sim_span={sim_span and round(sim_span,1)} rtf={rtf and round(rtf,2)} "
        f"max_sep={max(dvals) if dvals else None:.2f}m "
        f"final_sep={dvals[-1] if dvals else None:.2f}m"
    )

print("--- pilot rendezvous segment (nominal theta) ---")
for d in sorted(PILOT.glob("episode_??")):
    sj = d / "summary.json"
    if not sj.exists():
        continue
    s = json.loads(sj.read_text())
    steps = {x.get("type"): x for x in s.get("steps") or []}
    print(
        f"{d.name}: mission_s={s.get('mission_s')} "
        + " ".join(f"{k}={steps[k].get('wall_s')}" for k in ("dock", "approach_tag", "hoop", "rendezvous") if k in steps)
    )
