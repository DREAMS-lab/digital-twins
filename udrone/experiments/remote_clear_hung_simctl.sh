#!/usr/bin/env bash
set -euo pipefail
# Kill only the hung host-side `simctl restart` bash (from 10:43), not the sim.
echo "before:"
ps aux | grep -E "[s]imctl restart" || echo none
# The hung process is on the HOST (docker exec wrapper), pid from preflight was 846744
if ps -p 846744 >/dev/null 2>&1; then
  echo "killing hung 846744"
  kill 846744 || true
  sleep 2
  kill -9 846744 2>/dev/null || true
fi
# Any other host-side hung simctl restart bash older than 30 min
ps -eo pid,etime,cmd | awk '/simctl restart/ && $0 !~ /awk/ {print}'
# Do NOT kill in-container px4/gz.
echo "after:"
ps aux | grep -E "[s]imctl restart" || echo none
docker exec digital-twin-aquatic bash -lc 'pgrep -a px4 | head; pgrep -af "gz sim" | head; timeout 5 simctl status | head -40'
