#!/usr/bin/env bash
set -euo pipefail
CTR=digital-twin-aquatic
echo "=== stop host campaign ==="
pkill -f '/home/jdas/digital-twins/udrone/experiments/pilot_then_cem_host.sh' || true
sleep 1
pgrep -af pilot_then_cem || echo no_campaign
# release lock
rm -f /tmp/coral_pilot_cem.lock
echo "=== stop in-container simctl restarts ==="
docker exec "$CTR" bash -lc '
# kill only simctl restart shells, not the whole sim
for p in $(pgrep -f "/usr/local/bin/simctl restart" || true); do
  echo kill_simctl $p
  kill "$p" 2>/dev/null || true
done
sleep 2
for p in $(pgrep -f "/usr/local/bin/simctl restart" || true); do
  kill -9 "$p" 2>/dev/null || true
done
pgrep -af simctl || echo no_simctl
'
echo "=== current sim ==="
docker exec "$CTR" bash -lc 'simctl status | head -25' || true
