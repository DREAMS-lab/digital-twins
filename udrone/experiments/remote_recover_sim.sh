#!/usr/bin/env bash
set -euo pipefail
CTR=digital-twin-aquatic
echo "=== status now ==="
docker exec "$CTR" bash -lc 'simctl status; echo ---; simctl logs 80 | tail -80'
echo "=== kill stray simctl ==="
docker exec "$CTR" bash -lc '
for p in $(pgrep -f "/usr/local/bin/simctl restart" || true); do kill -9 "$p" 2>/dev/null || true; done
rm -f /root/.sim_hold /tmp/simctl_restart.lock
'
echo "=== fresh restart ==="
timeout 300 docker exec "$CTR" simctl restart
echo "=== settle 30s ==="
sleep 30
docker exec "$CTR" bash -lc '
simctl status
# poll RTF
for i in 1 2 3 4 5 6; do
  sleep 5
  simctl status | grep -E "sim speed|verdict|latch" || true
done
pgrep -af coral_behaviours || nohup /usr/local/bin/coral_behaviours.sh >>/root/log/coral_behaviours.log 2>&1 &
'
