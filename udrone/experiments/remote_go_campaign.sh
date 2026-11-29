#!/usr/bin/env bash
# One-shot: stop races → recover sim → launch pilot+CEM. Run on dreamslab only.
set -euo pipefail
CTR=digital-twin-aquatic
exec 9>/tmp/coral_go_campaign.lock
if ! flock -n 9; then
  echo "GO_BUSY"
  exit 1
fi

echo "=== STOP RACES $(date -Is) ==="
pkill -f '/tmp/remote_recover_sim2.sh' || true
pkill -f 'pilot_then_cem_host.sh' || true
# Host-side docker exec simctl wrappers
pkill -f 'docker exec digital-twin-aquatic simctl restart' || true
pkill -f 'timeout .*docker exec digital-twin-aquatic simctl' || true
sleep 2

docker exec "$CTR" bash -lc '
  # kill in-container restart shells only (exact argv)
  for p in $(pgrep -x bash || true); do
    cmd=$(tr "\0" " " < /proc/$p/cmdline 2>/dev/null || true)
    case "$cmd" in
      *"/usr/local/bin/simctl restart"*) echo "kill in-ctr $p"; kill "$p" 2>/dev/null || true ;;
    esac
  done
  sleep 2
  rm -f /root/.sim_hold /tmp/simctl_restart.lock
'
rm -f /tmp/coral_pilot_cem.lock
sleep 2
echo "remaining:"
pgrep -af 'simctl restart|remote_recover|pilot_then_cem' || echo none

echo "=== RESTART $(date -Is) ==="
set +e
timeout 360 docker exec "$CTR" simctl restart
rc=$?
set -e
echo "restart_rc=$rc $(date -Is)"
if [ "$rc" -ne 0 ]; then
  echo "RESTART_FAILED"
  docker exec "$CTR" simctl status | head -30 || true
  exit 1
fi

echo "=== SETTLE $(date -Is) ==="
sleep 40
docker exec "$CTR" simctl status | head -25

# Wait for non-frozen RTF
ok=0
for i in $(seq 1 18); do
  st=$(docker exec "$CTR" simctl status 2>/dev/null || true)
  echo "poll $i"
  echo "$st" | grep -E "sim speed|verdict|latch" || true
  if echo "$st" | grep -q "verdict: OK" && echo "$st" | grep -q "attached"; then
    # require both speeds > 0.5
    speeds=$(echo "$st" | sed -n 's/.*sim speed \([0-9.]*\)x.*/\1/p')
    good=1
    for s in $speeds; do
      awk -v s="$s" 'BEGIN{exit !(s+0 >= 0.5)}' || good=0
    done
    if [ "$good" -eq 1 ]; then
      ok=1
      break
    fi
  fi
  sleep 10
done
if [ "$ok" -ne 1 ]; then
  echo "SIM_NOT_READY_AFTER_SETTLE"
  docker exec "$CTR" simctl status | head -30
  exit 2
fi

docker exec "$CTR" bash -lc '
  if ! pgrep -f "python3 -u /root/udrone_boat/behaviours/coral_behaviours.py" >/dev/null; then
    nohup /usr/local/bin/coral_behaviours.sh >>/root/log/coral_behaviours.log 2>&1 &
    sleep 3
  fi
  pgrep -af "python3 -u /root/udrone_boat/behaviours/coral_behaviours.py"
'

# Install latest host script
cp /tmp/pilot_then_cem_host.sh /home/jdas/digital-twins/udrone/experiments/pilot_then_cem_host.sh
sed -i 's/\r$//' /home/jdas/digital-twins/udrone/experiments/pilot_then_cem_host.sh

echo "=== LAUNCH CAMPAIGN $(date -Is) ==="
: > /tmp/coral_pilot_cem_campaign.log
nohup bash /home/jdas/digital-twins/udrone/experiments/pilot_then_cem_host.sh \
  >/tmp/coral_pilot_cem_nohup.out 2>&1 &
echo $! >/tmp/coral_pilot_cem.pid
sleep 3
echo "campaign_pid=$(cat /tmp/coral_pilot_cem.pid)"
head -30 /tmp/coral_pilot_cem_campaign.log || true
pgrep -af pilot_then_cem_host || true
echo "GO_DONE $(date -Is)"
