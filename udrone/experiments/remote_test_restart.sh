#!/usr/bin/env bash
set -euo pipefail
CTR=digital-twin-aquatic
echo "RESTART_BEGIN $(date -Is)"
# 8 minute budget; baseline restarts completed historically
if timeout 480 docker exec "$CTR" simctl restart; then
  echo "RESTART_OK $(date -Is)"
else
  echo "RESTART_TIMEOUT_OR_FAIL $? $(date -Is)"
  docker exec "$CTR" bash -lc 'pgrep -af simctl || true; simctl status | head -30'
  exit 1
fi
docker exec "$CTR" bash -lc '
# coral may need restart after simctl
pgrep -af "python3 -u .*/coral_behaviours.py" || (nohup /usr/local/bin/coral_behaviours.sh >>/root/log/coral_behaviours.log 2>&1 &)
sleep 3
simctl status | head -25
set +u; source /opt/ros/humble/setup.bash; source /root/ros2_ws/install/setup.bash; set -u
export ROS_DOMAIN_ID=84
timeout 8 ros2 topic echo /coral/status --once 2>/dev/null | head -20 || echo no_status_yet
'
echo "TEST_RESTART_DONE $(date -Is)"
