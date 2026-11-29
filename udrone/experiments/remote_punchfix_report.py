#!/usr/bin/env python3
"""Punch-fix episodes: verdict contact fields and the punch log lines.

Usage: remote_punchfix_report.py <root> [depth]   (depth 1: root/ic_*, 2: root/*/ic_*)
"""
import glob
import json
import os
import re
import sys

ROOT = sys.argv[1]
DEPTH = int(sys.argv[2]) if len(sys.argv) > 2 else 1
VERBOSE = os.environ.get("VERBOSE", "1") == "1"
sys.path.insert(0, "/root/udrone_boat/experiments")
import episode_rank as er  # noqa: E402

pat = os.path.join(ROOT, "ic_*") if DEPTH == 1 else os.path.join(ROOT, "*", "ic_*")
PATS = {
    "punch": r"HOOP_PUNCH[^\n]*|HOOP_THROUGH[^\n]*",
    "settle": r"HOOP_SETTLE[^\n]*",
    "touch": r"HOOP_TOUCH[^\n]*",
    "abort": r"HOOP_(?:PUNCH_ABORT|BACKOUT|LEAVE)[^\n]*|punch abort[^\n]*",
    "goaround": r"HOOP_GOAROUND[^\n]*",
}
tot = {"n": 0, "pass": 0, "touched": 0}
for ep in sorted(glob.glob(pat)):
    sp = os.path.join(ep, "summary.json")
    if not os.path.exists(sp):
        print(os.path.relpath(ep, ROOT), "no summary")
        continue
    s = json.load(open(sp))
    v = s.get("hoop_verdict") or {}
    tot["n"] += 1
    tot["pass"] += 1 if s.get("hoop_pass") else 0
    tot["touched"] += 1 if int(v.get("ring_touch_n") or 0) > 0 else 0
    txt = ""
    for log in glob.glob(os.path.join(ep, "runs", "*", "*")) + glob.glob(os.path.join(ep, "*.log")):
        try:
            t = open(log, errors="replace").read()
        except (IsADirectoryError, OSError):
            continue
        if "HOOP_PARAMS" in t:
            txt = t
            break
    n = {k: len(re.findall(p, txt)) for k, p in PATS.items()}
    print(f"{os.path.relpath(ep, ROOT)} phase={s.get('ic_phase_s')} pass={s.get('hoop_pass')} "
          f"sim_s={s.get('hoop_sim_s')} touch_n={v.get('ring_touch_n')} clear_min={v.get('ring_clear_min_m')} "
          f"real_miss={v.get('real_miss_m')} reacq={v.get('reacquire_n')} "
          f"settle_lines={n['settle']} goaround={n['goaround']} key={er.key_for(s)}")
    if VERBOSE:
        m = re.search(r"HOOP_PARAMS[^\n]*", txt)
        if m:
            print("    ", m.group(0)[:260])
        lines = [ln for ln in txt.splitlines()
                 if re.match(r"HOOP_(SETTLE|TOUCH|THROUGH|PUNCH|EXIT|PASS|GOAROUND|ABORT|LEAVE|BACK)", ln)]
        # Settle lines can be many: keep the first two and last two of each run.
        out, run = [], []
        for ln in lines + ["END"]:
            if ln.startswith("HOOP_SETTLE"):
                run.append(ln)
                continue
            if run:
                out += run[:2] + ([f"... {len(run) - 4} more HOOP_SETTLE"] if len(run) > 4 else []) + (run[-2:] if len(run) > 2 else [])
                run = []
            if ln != "END":
                out.append(ln)
        for ln in out[:40]:
            print("    ", ln[:200])
print("TOTAL", tot)
