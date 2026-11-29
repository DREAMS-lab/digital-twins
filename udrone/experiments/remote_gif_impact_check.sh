#!/usr/bin/env bash
set -euo pipefail
CTR=digital-twin-aquatic
echo "=== campaign / restart races ==="
pgrep -af 'pilot_then_cem|remote_go|simctl restart|view_recorder|mission_kiwanis' || echo none
echo "=== sim ==="
docker exec "$CTR" simctl status 2>&1 | head -25 || true
echo "=== import / X11 load inside ctr ==="
docker exec "$CTR" bash -lc '
pgrep -af "import -window" || echo no_import
pgrep -af episode_view_recorder || echo no_recorder
# recent views dirs
ls -ltd /root/log/coral_*/episode_*/views 2>/dev/null | head -5 || true
ls -ltd /root/log/coral_pilot_full_20261128/episode_*/views 2>/dev/null | head -5 || true
# gz GUI cpu
ps -o pid,pcpu,pmem,etime,cmd -p $(pgrep -f "^gz sim -g" | head -1) 2>/dev/null || echo no_gz_gui
ps -o pid,pcpu,pmem,etime,cmd -p $(pgrep -f "^gz sim .*-s" | head -1) 2>/dev/null || echo no_gz_server
'
echo "=== host load ==="
uptime
