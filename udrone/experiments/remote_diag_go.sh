#!/usr/bin/env bash
set -euo pipefail
echo "=== processes ==="
pgrep -af 'remote_go_campaign|pilot_then_cem|simctl restart|remote_recover' || echo none
echo "=== go log ==="
wc -l /tmp/coral_go_campaign.out /tmp/coral_pilot_cem_campaign.log 2>/dev/null || true
tail -80 /tmp/coral_go_campaign.out
echo "=== pilot results so far ==="
ls /tmp/coral_pilot_full_20261128/tree/episode_* 2>/dev/null || true
ls /root/log/coral_pilot_full_20261128 2>/dev/null || \
  docker exec digital-twin-aquatic ls /root/log/coral_pilot_full_20261128 2>/dev/null || true
echo "=== sim ==="
docker exec digital-twin-aquatic simctl status | head -25
echo "=== hold ==="
docker exec digital-twin-aquatic ls -la /root/.sim_hold 2>&1 || true
