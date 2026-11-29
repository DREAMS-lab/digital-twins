#!/usr/bin/env bash
set -euo pipefail
CTR=digital-twin-aquatic
echo "STATUS_BEFORE $(date -Is)"
docker exec "$CTR" simctl status | head -25 || true

echo "CLEAR_HOLD $(date -Is)"
docker exec "$CTR" bash -lc 'rm -f /root/.sim_hold /tmp/simctl_restart.lock; true'

echo "RESTART $(date -Is)"
# Run restart with an outer timeout; do not pkill during restart.
set +e
timeout 360 docker exec "$CTR" simctl restart
rc=$?
set -e
echo "RESTART_RC=$rc $(date -Is)"

echo "SETTLE $(date -Is)"
sleep 45
docker exec "$CTR" simctl status | head -25 || true

# Start coral if missing (exact path match via pgrep -f python coral path)
docker exec "$CTR" bash -lc '
if ! pgrep -f "python3 -u /root/udrone_boat/behaviours/coral_behaviours.py" >/dev/null; then
  nohup /usr/local/bin/coral_behaviours.sh >>/root/log/coral_behaviours.log 2>&1 &
  sleep 3
fi
pgrep -af "python3 -u /root/udrone_boat/behaviours/coral_behaviours.py" || echo NO_CORAL
'

echo "RTF_POLL $(date -Is)"
for i in 1 2 3 4 5 6 7 8; do
  sleep 10
  echo "--- poll $i ---"
  docker exec "$CTR" simctl status | grep -E "sim speed|verdict|latch|px4" || true
done
echo "DONE $(date -Is)"
