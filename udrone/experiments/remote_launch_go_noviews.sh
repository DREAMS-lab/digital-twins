#!/usr/bin/env bash
# After hard recover: launch pilot+CEM with views off.
set -euo pipefail
CTR=digital-twin-aquatic

cp /tmp/pilot_then_cem_host.sh /home/jdas/digital-twins/udrone/experiments/pilot_then_cem_host.sh
sed -i 's/\r$//' /home/jdas/digital-twins/udrone/experiments/pilot_then_cem_host.sh

# Deploy experiment bits (no views needed, but keep drivers current)
docker exec "$CTR" mkdir -p /root/udrone_boat/experiments /root/udrone_boat/behaviours
for f in mission_kiwanis_circle.py episode_rank.py cem_prepare_gen.py cem_finalize_gen.py \
         campaign_overlay_gif.py print_summary.py; do
  docker cp "/home/jdas/digital-twins/udrone/experiments/$f" \
    "$CTR:/root/udrone_boat/experiments/$f" 2>/dev/null || true
done
docker cp /home/jdas/digital-twins/udrone/behaviours/theta.py \
  "$CTR:/root/udrone_boat/behaviours/theta.py" || true
docker cp /home/jdas/digital-twins/udrone/behaviours/theta.json \
  "$CTR:/root/udrone_boat/behaviours/theta.json" || true

rm -f /tmp/coral_pilot_cem.lock
: > /tmp/coral_pilot_cem_campaign.log
export N_PILOT="${N_PILOT:-10}"
export N_CEM="${N_CEM:-4}"
nohup env N_PILOT="$N_PILOT" N_CEM="$N_CEM" \
  bash /home/jdas/digital-twins/udrone/experiments/pilot_then_cem_host.sh \
  >/tmp/coral_pilot_cem_nohup.out 2>&1 &
echo $! >/tmp/coral_pilot_cem.pid
sleep 4
echo "campaign_pid=$(cat /tmp/coral_pilot_cem.pid)"
head -40 /tmp/coral_pilot_cem_campaign.log || true
pgrep -af pilot_then_cem_host || true
