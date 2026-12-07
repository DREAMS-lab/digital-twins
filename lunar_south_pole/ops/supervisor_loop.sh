#!/bin/bash
# Respawn loop for the southpole mission supervisor (ops/lunar_supervisor.py).
# Started by lunar_supervisor.sh; log /root/log/lunar_supervisor.log.
export ROS_DOMAIN_ID=${LUNAR_ROS_DOMAIN_ID:-32} GZ_PARTITION=lunar_south_pole
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source /root/ros2_ws/install/setup.bash
cd /root/lunar_south_pole/ops || exit 1
while true; do
  python3 lunar_supervisor.py >> /root/log/lunar_supervisor.log 2>&1
  sleep 3
done
