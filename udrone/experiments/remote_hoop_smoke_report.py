#!/usr/bin/env python3
"""Hoop-only episodes: start pose, verdict, timing, runner parameters."""
import glob
import json
import math
import os
import re
import sys

ROOT = sys.argv[1] if len(sys.argv) > 1 else "/root/log/coral_hoop_smoke_20261128"
HOOP = (6.0, 0.0, -4.626)
sys.path.insert(0, "/root/udrone_boat/experiments")
import episode_rank as er  # noqa: E402

for ep in sorted(glob.glob(os.path.join(ROOT, "ic_*"))):
    s = json.load(open(os.path.join(ep, "summary.json")))
    start = (s.get("ic_phase") or {}).get("auv_xyz") or (s.get("ic") or {}).get("auv_xyz")
    d = math.dist(start[:2], HOOP[:2]) if start else None
    v = s.get("hoop_verdict") or {}
    print(f"{os.path.basename(ep)} phase={s.get('ic_phase_s')} start={start} "
          f"d_hoop_xy={d and round(d, 1)} result={s.get('result')} pass={s.get('hoop_pass')} "
          f"hoop_sim_s={s.get('hoop_sim_s')} reacq={v.get('reacquire_n')} "
          f"real_miss={v.get('real_miss_m')} exit_miss={v.get('exit_miss_m')} key={er.key_for(s)}")
    for log in glob.glob(os.path.join(ep, "runs", "*", "*")):
        try:
            txt = open(log, errors="replace").read()
        except (IsADirectoryError, OSError):
            continue
        for pat in ("HOOP_PARAMS[^\n]*", "HOOP_MAP[^\n]*", "HOOP_CORRIDOR[^\n]*"):
            m = re.search(pat, txt)
            if m:
                print("   ", os.path.basename(log), m.group(0)[:160])
