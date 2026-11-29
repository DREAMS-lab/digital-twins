#!/usr/bin/env bash
set -euo pipefail
nohup bash /tmp/remote_recover_sim2.sh >/tmp/coral_recover_sim.log 2>&1 &
echo $! >/tmp/coral_recover_sim.pid
echo "started $(cat /tmp/coral_recover_sim.pid)"
sleep 2
head -20 /tmp/coral_recover_sim.log
