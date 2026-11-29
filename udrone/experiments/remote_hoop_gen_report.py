#!/usr/bin/env python3
"""Per-candidate, per-start table for one hoop CEM generation."""
import json
import os
import statistics as st
import sys

OUT = sys.argv[1] if len(sys.argv) > 1 else "/root/log/coral_hoop_cem_20261128"
GEN = int(sys.argv[2]) if len(sys.argv) > 2 else 0
rep = json.load(open(os.path.join(OUT, f"generation_{GEN:02d}.json")))
plan = json.load(open(os.path.join(OUT, f"plan_gen{GEN:02d}.json")))
keys = rep["keys"]
print("ics", [ic["phase_s"] for ic in rep["ics"]])
print("order", rep["ordered"], "elite", rep["elite_ids"])
print("cand rank | " + " ".join(f"{k[:10]:>10}" for k in keys) + " | sim_s per start | pass | reacq | mean")
per_ic = [[] for _ in rep["ics"]]
for r in sorted(rep["records"], key=lambda r: r["mean_rank"]):
    i = r["candidate"]
    times, reacq, passes = [], [], 0
    for j in range(len(rep["ics"])):
        s = json.load(open(os.path.join(OUT, f"candidate_{i:02d}", f"ic_{j:02d}", "summary.json")))
        t = s.get("hoop_sim_s")
        times.append(t)
        per_ic[j].append(t)
        passes += 1 if s.get("hoop_pass") else 0
        reacq.append((s.get("hoop_verdict") or {}).get("reacquire_n"))
    vals = " ".join(f"{r['block_params'][k]:>10.3f}" for k in keys)
    print(f"{i:>4} {r['mean_rank']:>4.2f} | {vals} | {times} | {passes}/{len(times)} | {reacq} | {st.mean(times):.1f}")
print("per-start mean / min / max:")
for j, ts in enumerate(per_ic):
    print(f"  ic{j} phase={rep['ics'][j]['phase_s']}: {st.mean(ts):.1f} / {min(ts):.1f} / {max(ts):.1f}")
print("mu      ", {k: round(plan["mu"][k], 3) for k in keys})
print("mu_next ", rep["mu_next"])
print("sigma_next", [round(s, 3) for s in rep["sigma_next"]])
