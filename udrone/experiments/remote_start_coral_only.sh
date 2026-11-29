#!/usr/bin/env bash
set -euo pipefail
CTR=digital-twin-aquatic
docker exec -d "$CTR" /bin/bash -c 'mkdir -p /root/log; nohup /usr/local/bin/coral_behaviours.sh >>/root/log/coral_behaviours.log 2>&1 &'
sleep 5
docker exec "$CTR" /bin/bash -c 'pgrep -a python3 | grep coral_behaviours || echo NOT_RUNNING'
docker exec "$CTR" /bin/bash -c 'tail -25 /root/log/coral_behaviours.log'
