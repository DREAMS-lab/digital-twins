#!/usr/bin/env bash
# Hard recover: kill hung restarts, stop sim, start sim, wait for OK.
set -uo pipefail
CTR=digital-twin-aquatic
exec 9>/tmp/coral_hard_recover.lock
flock -n 9 || { echo BUSY; exit 1; }

echo "=== kill hung restarts $(date -Is) ==="
pkill -9 -f 'remote_go_campaign.sh' || true
pkill -9 -f 'pilot_then_cem_host.sh' || true
pkill -9 -f 'docker exec digital-twin-aquatic simctl' || true
docker exec "$CTR" bash -lc '
  for p in $(pgrep -x bash || true); do
    cmd=$(tr "\0" " " < /proc/$p/cmdline 2>/dev/null || true)
    case "$cmd" in
      *"/usr/local/bin/simctl restart"*|*" /usr/local/bin/simctl start"*|*" /usr/local/bin/simctl stop"*)
        echo "kill $p"; kill -9 "$p" 2>/dev/null || true ;;
    esac
  done
  rm -f /root/.sim_hold /tmp/simctl_restart.lock
'
sleep 3
pgrep -af 'simctl restart|remote_go|pilot_then' || echo cleared

echo "=== simctl stop $(date -Is) ==="
docker exec "$CTR" bash -lc 'rm -f /root/.sim_hold; /usr/local/bin/simctl stop' || true
sleep 8

echo "=== simctl start $(date -Is) ==="
set +e
timeout 360 docker exec "$CTR" /usr/local/bin/simctl start
echo "start_rc=$?"
set -e
sleep 45

echo "=== status $(date -Is) ==="
docker exec "$CTR" simctl status | head -30

for i in $(seq 1 24); do
  st=$(docker exec "$CTR" simctl status 2>/dev/null || true)
  echo "--- poll $i ---"
  echo "$st" | grep -E "sim speed|verdict|latch|px4 1" || true
  if echo "$st" | grep -q "verdict: OK"; then
    echo "SIM_OK"
    docker exec "$CTR" bash -lc '
      if ! pgrep -f "python3 -u /root/udrone_boat/behaviours/coral_behaviours.py" >/dev/null; then
        nohup /usr/local/bin/coral_behaviours.sh >>/root/log/coral_behaviours.log 2>&1 &
        sleep 3
      fi
      pgrep -af "python3 -u /root/udrone_boat/behaviours/coral_behaviours.py" || true
    '
    exit 0
  fi
  sleep 10
done
echo "SIM_STILL_BAD"
exit 2
