import glob
import json
import os

ROOTS = ["/root/log/coral_pilot_full_20261128", "/root/log/coral_noise_short_20261128",
         "/root/log/coral_registry_smoke_20261128"]
for root in ROOTS:
    for path in sorted(glob.glob(os.path.join(root, "*", "events.jsonl"))):
        acc = None
        out = []
        for line in open(path):
            try:
                e = json.loads(line)
            except ValueError:
                continue
            cid = str(e.get("id", ""))
            if "-dock-" not in cid:
                continue
            t = e.get("t_wall")
            if e.get("type") == "accepted" and acc is None:
                acc = t
            if e.get("type") in ("dock_done", "failed") and acc is not None:
                out.append("%s %.2fs %s" % (e["type"], t - acc, e.get("reason", e.get("state", ""))))
                break
        print(os.path.relpath(path, "/root/log"), "|", "; ".join(out) or "no dock events")
