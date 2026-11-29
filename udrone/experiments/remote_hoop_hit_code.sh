#!/usr/bin/env bash
CTR=digital-twin-aquatic
echo "== code mtimes vs campaign"
docker exec $CTR ls -l --time-style=+%F_%T \
  /root/udrone_boat/behaviours/run_hoop.py \
  /root/udrone_boat/behaviours/hoop_geom.py \
  /root/udrone_boat/behaviours/hoop_mpc.py
echo "campaign: 2026-11-29 13:18 → 15:10 MST"
echo "== does container run_hoop call punch_abort?"
docker exec $CTR grep -n "punch_abort\|PUNCH_ABORT\|HOOP_PUNCH_GO\|punch_aligned" \
  /root/udrone_boat/behaviours/run_hoop.py | head -20
echo "== coral_hoop.log size / punch lines with timestamps if any"
docker exec $CTR bash -lc '
  ls -l --time-style=+%F_%T /tmp/coral_hoop.log
  wc -l /tmp/coral_hoop.log
  grep -nE "HOOP_PUNCH|HOOP_PARAMS|HOOP_EXIT|HOOP_VERDICT" /tmp/coral_hoop.log | head -40
  echo ---
  grep -cE "HOOP_PUNCH_GO|HOOP_PUNCH_ABORT|HOOP_PARAMS|HOOP_EXIT" /tmp/coral_hoop.log
'
echo "== episode run logs (any HOOP_PUNCH)?"
docker exec $CTR bash -lc '
  grep -rlas HOOP_PUNCH /root/log/coral_hoop_cem_v2_20261129 --include="*" 2>/dev/null | head
  # also check summary of generation
  python3 - <<EOF
import json
g=json.load(open("/root/log/coral_hoop_cem_v2_20261129/generation_00.json"))
print("elites", g.get("elites"))
print("keys", list(g)[:20])
for k in ("mu_next","sigma_next","report"):
  if k in g: print(k, str(g[k])[:300])
EOF
'
exit 0
