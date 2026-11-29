#!/usr/bin/env python3
import json
from pathlib import Path

g = json.loads(Path("/root/log/coral_cem_full_g0_20261128/generation_00.json").read_text())
print(json.dumps(g["records"][0], indent=2)[:2000])
print("---")
for r in g["records"]:
    print(json.dumps({k: r.get(k) for k in sorted(r.keys()) if k != "theta"}))
