#!/bin/bash
# Start the moonfall mission supervisor's respawn loop unless it is already running.
#   moonfall_supervisor.sh [--restart]
if [ "${1:-}" = "--restart" ]; then
  pkill -f '[s]upervisor_loop.sh' || true
  pkill -f '[m]oonfall_supervisor.py' || true
  sleep 1
fi
pgrep -f '[s]upervisor_loop.sh' > /dev/null && exit 0
mkdir -p /root/log
setsid nohup bash /usr/local/bin/moonfall_supervisor_loop.sh > /dev/null 2>&1 < /dev/null &
echo "moonfall supervisor started"
