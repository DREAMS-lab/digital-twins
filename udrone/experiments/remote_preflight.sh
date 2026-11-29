#!/usr/bin/env bash
set -euo pipefail
CTR=digital-twin-aquatic
echo "=== container ==="
docker ps --filter name=digital-twin-aquatic --format '{{.Status}} {{.Image}}'
echo "=== coral / gz / px4 ==="
docker exec "$CTR" bash -lc '
pgrep -a python3 | grep -E "coral_behaviours|tag_detector" || echo no_coral
pgrep -a gz | head -5 || true
pgrep -a px4 | head -5 || true
ls /root/udrone_boat/experiments/mission_kiwanis_circle.py \
   /root/udrone_boat/experiments/cem_full_mission.py \
   /root/udrone_boat/behaviours/theta.json
echo DISPLAY=$DISPLAY
# latch / status peek
set +u; source /opt/ros/humble/setup.bash; source /root/ros2_ws/install/setup.bash; set -u
export ROS_DOMAIN_ID=84
timeout 3 ros2 topic echo /coral/status --once 2>/dev/null | head -40 || echo no_status
'
echo "=== hung simctl? ==="
ps aux | grep -E "[s]imctl restart|[d]ocker exec.*simctl" | head -10 || echo none
echo "=== disk ==="
df -h / | tail -1
docker exec "$CTR" bash -lc 'df -h /root | tail -1; du -sh /root/PX4-Autopilot/build/px4_sitl_default/rootfs/log 2>/dev/null | head'
echo "=== how restart ==="
docker exec "$CTR" bash -lc 'which simctl; head -80 /usr/local/bin/simctl 2>/dev/null | head -80'
