#!/usr/bin/env python3
import json
from pathlib import Path

g = json.loads(Path("/root/log/coral_cem_full_g0_20261128/generation_00.json").read_text())
print("elite", g["elite_ids"])
print("ordered", g["ordered"])
print("mu_next", json.dumps(g["mu_next"], indent=2))
for r in g["records"]:
    print(
        f"cand{r['candidate']}: complete={r.get('complete')} latched={r.get('latched')} "
        f"score={r.get('score')} t_total={r.get('t_total')} why={r.get('why')}"
    )

pilot = Path("/root/log/coral_pilot_full_20261128")
print("--- pilot ---")
for ep in sorted(pilot.glob("episode_*")):
    summary = ep / "summary.json"
    if not summary.exists():
        # fall back to episode json
        cands = list(ep.glob("*.json"))
        print(ep.name, "files", [p.name for p in cands][:5])
        continue
    s = json.loads(summary.read_text())
    print(
        f"{ep.name}: complete={s.get('complete')} latched={s.get('latched')} "
        f"rows={s.get('rows')} steps={s.get('steps')}"
    )
