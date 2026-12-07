#!/bin/bash
# Start the southpole mission supervisor's respawn loop unless it is already running.
# It lives outside ros/, so stop_lunar.sh (and the resets it runs) leave it up.
#   lunar_supervisor.sh [--restart]
if [ "${1:-}" = "--restart" ]; then
  pkill -f '[l]unar_supervisor_loop.sh' || true
  pkill -f '[l]unar_supervisor.py' || true
  sleep 1
fi
pgrep -f '[l]unar_supervisor_loop.sh' > /dev/null && exit 0
mkdir -p /root/log
setsid nohup bash /usr/local/bin/lunar_supervisor_loop.sh > /dev/null 2>&1 < /dev/null &
echo "southpole supervisor started"
