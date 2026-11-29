#!/usr/bin/env python3
"""Compare incumbent short-episode noise to CEM gen-0 candidate spread (sim seconds)."""
import csv
import json
import math
import statistics as st
from pathlib import Path


def ep_stats(d):
    s = json.loads((d / "summary.json").read_text())
    rows = list(csv.DictReader(open(d / "states.csv", newline="")))
    rdv = 0.0
    seps = []
    for a, b in zip(rows, rows[1:]):
        try:
            dt = float(b["t_sim"]) - float(a["t_sim"])
        except ValueError:
            continue
        if 0 <= dt <= 2 and a.get("phase") == "rendezvous":
            rdv += dt
            try:
                seps.append(math.hypot(float(a["boat_x"]) - float(a["auv_x"]),
                                       float(a["boat_y"]) - float(a["auv_y"])))
            except ValueError:
                pass
    return {
        "name": d.name, "latched": s.get("latched"), "mission_s": s.get("mission_s"),
        "rdv_sim_s": round(rdv, 1), "max_sep_m": round(max(seps), 2) if seps else None,
    }


def report(label, root, pat):
    eps = [ep_stats(d) for d in sorted(Path(root).glob(pat)) if (d / "states.csv").exists()]
    print(f"=== {label} ===")
    for e in eps:
        print(f"  {e['name']}: latched={e['latched']} rdv_sim_s={e['rdv_sim_s']} "
              f"wall={e['mission_s']} max_sep={e['max_sep_m']}m")
    t = [e["rdv_sim_s"] for e in eps if e["latched"]]
    if len(t) >= 2:
        print(f"  n={len(t)} mean={st.mean(t):.1f} sd={st.stdev(t):.1f} "
              f"min={min(t):.1f} max={max(t):.1f}")
    return t


inc = report("incumbent theta x N (noise floor)", "/root/log/coral_noise_short_20261128", "rep_??")
cem = report("CEM gen 0 candidates", "/root/log/coral_cem_full_g0_20261128", "candidate_??")
if len(inc) >= 2 and cem:
    lo, hi = min(inc), max(inc)
    inside = [c for c in cem if lo <= c <= hi]
    print(f"CEM candidates inside incumbent range [{lo:.1f}, {hi:.1f}]: {len(inside)}/{len(cem)}")
