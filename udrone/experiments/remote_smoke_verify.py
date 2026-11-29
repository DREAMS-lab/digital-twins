#!/usr/bin/env python3
"""Compare the smoke episode's approach parameters with the pre-registry pilot run."""
import json
from pathlib import Path

KEYS = ("tag_id", "standoff_m", "depth_m", "arrive_m", "depth_tol_m", "speed_mps",
        "settle_s", "timeout_s", "tag_size_m", "search_budget_s", "search_r0_m",
        "search_r_max_m", "mode", "center_east_m", "center_north_m")


def approach(path):
    s = json.loads(Path(path).read_text())
    ev = next(x for x in s["steps"] if x["type"] == "approach_tag")["event"]
    return s, {k: ev.get(k) for k in KEYS}


smoke, a = approach("/root/log/coral_registry_smoke_20261128/rep_00/summary.json")
_, b = approach("/root/log/coral_pilot_full_20261128/episode_01/summary.json")
diff = {k: (b[k], a[k]) for k in KEYS if a[k] != b[k]}
print("approach params identical to pilot:", not diff, diff or "")
print("registry:", json.dumps(smoke.get("registry"), indent=1))
print("theta_sha256:", smoke.get("theta_sha256"))
print("result:", smoke.get("result"), "mission_s:", smoke.get("mission_s"))
