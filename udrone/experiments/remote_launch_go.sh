#!/usr/bin/env bash
set -euo pipefail
# kill any prior go launcher
pkill -f '/tmp/remote_go_campaign.sh' || true
sleep 1
nohup bash /tmp/remote_go_campaign.sh >/tmp/coral_go_campaign.out 2>&1 &
echo $! >/tmp/coral_go_campaign.pid
echo "go_pid=$(cat /tmp/coral_go_campaign.pid)"
sleep 3
head -40 /tmp/coral_go_campaign.out
