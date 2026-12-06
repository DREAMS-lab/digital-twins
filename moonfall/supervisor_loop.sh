#!/bin/bash
# Respawn loop for the moonfall mission supervisor (behaviours/moonfall_supervisor.py).
# Started by moonfall_supervisor.sh; log /root/log/moonfall_supervisor.log.
export ROS_DOMAIN_ID=63 GZ_PARTITION=moonfall
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source /root/ros2_ws/install/setup.bash
cd /root/moonfall/behaviours || exit 1
while true; do
  python3 moonfall_supervisor.py >> /root/log/moonfall_supervisor.log 2>&1
  sleep 3
done
