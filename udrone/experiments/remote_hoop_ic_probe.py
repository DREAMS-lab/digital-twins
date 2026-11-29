#!/usr/bin/env python3
"""Pilot episodes: spawn pose, pose at hoop start, hoop timings."""
import csv
import glob
import json
import math
import os
import sys

ROOT = sys.argv[1] if len(sys.argv) > 1 else "/root/log/coral_pilot_full_20261128"
HOOP = (6.0, 0.0, -4.626)

for ep in sorted(glob.glob(os.path.join(ROOT, "episode_*"))):
    try:
        s = json.load(open(os.path.join(ep, "summary.json")))
    except Exception as ex:
        print(os.path.basename(ep), "no summary", ex)
        continue
    ic = s.get("ic") or {}
    print("==", os.path.basename(ep), s.get("result"), "hoop_pass", s.get("hoop_pass"),
          "ic boat", ic.get("boat_xyz"), "yaw %.2f" % float(ic.get("boat_yaw") or 0))
    starts = {}
    for st in s.get("steps", []):
        ev = st.get("event") or {}
        print("   step", st.get("type"), "ok", st.get("ok"), "wall_s", st.get("wall_s"),
              "t_wall", ev.get("t_wall"))
    v = os.path.join(ep, "hoop_verdict.json")
    if os.path.exists(v):
        hv = json.load(open(v))
        keep = {k: hv[k] for k in hv if not isinstance(hv[k], (list, dict))}
        print("   verdict", json.dumps(keep, sort_keys=True))
    # first state row where the hoop phase is active
    path = os.path.join(ep, "states.csv")
    if os.path.exists(path):
        rows = list(csv.DictReader(open(path)))
        if rows and ep.endswith("_00"):
            print("   states cols", list(rows[0].keys()))
        prev = None
        for r in rows:
            ph = r.get("phase") or r.get("auv_phase") or ""
            if ph != prev:
                try:
                    ax, ay, az = float(r["auv_x"]), float(r["auv_y"]), float(r["auv_z"])
                    d = math.dist((ax, ay, az), HOOP)
                    print("   phase", ph, "t", r.get("sim_t"), "auv (%.1f,%.1f,%.1f) d_hoop %.1f" % (ax, ay, az, d))
                except Exception:
                    print("   phase", ph, "t", r.get("sim_t"))
                prev = ph
