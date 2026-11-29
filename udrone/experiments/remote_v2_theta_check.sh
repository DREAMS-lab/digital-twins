#!/usr/bin/env bash
docker exec digital-twin-aquatic bash -lc '
  E=/root/log/coral_hoop_cem_v2_20261129/candidate_00/ic_00
  echo "== HOOP_PARAMS / param logging in run_hoop.py"
  grep -n "HOOP_PARAMS\|print(f\"HOOP_START\|HOOP_CFG" /root/udrone_boat/behaviours/run_hoop.py | head -5
  echo "== episode files"; ls -R $E | head -30
  echo "== params in episode logs"
  grep -rahoE "HOOP_(PARAMS|START|CFG)[^\"]{0,300}" $E | head -3
  echo "== hoop command sent"
  grep -ah "\"type\": \"hoop\"" $E/*.jsonl 2>/dev/null | head -2 | cut -c1-500
  echo "== candidate theta"; tr -d "\n " < /root/log/coral_hoop_cem_v2_20261129/candidate_00_theta.json; echo
'
