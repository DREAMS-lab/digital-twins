#!/usr/bin/env bash
docker exec digital-twin-aquatic bash -lc '
cd /root/log/coral_hoop_cem_g01_20261128
for e in candidate_06/ic_03 candidate_07/ic_02 candidate_04/ic_03; do
  echo "== $e"
  python3 - "$e" <<EOF
import json, sys
s = json.load(open(sys.argv[1] + "/summary.json"))
for st in s["steps"]:
    print("  ", st["type"], "ok", st["ok"], "why", st.get("why"), "wall_s", st.get("wall_s"), "sim_s", st.get("sim_s"))
EOF
  grep -h -oE "\"type\": \"(hoop_done|rejected|aborted)\"[^}]{0,200}" $e/events.jsonl | tail -3
  for r in $e/runs/*hoop*; do
    [ -f $r/summary.json ] && python3 -c "import json,sys; d=json.load(open(sys.argv[1])); print(\"   run\", {k: d[k] for k in list(d)[:12]})" $r/summary.json
  done
done
'
