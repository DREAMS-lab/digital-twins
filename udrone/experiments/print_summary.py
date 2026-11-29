#!/usr/bin/env python3
import json, os, sys
p = sys.argv[1] if len(sys.argv) > 1 else "summary.json"
print("exists", os.path.isfile(p))
if not os.path.isfile(p):
    raise SystemExit(1)
s = json.load(open(p))
print({k: s.get(k) for k in (
    "result", "latched", "mission_s", "theta_sha256", "circle_id", "duration_s",
)})
for x in s.get("steps") or []:
    print(" step", x.get("type"), "ok=", x.get("ok"), "why=", x.get("why"))
