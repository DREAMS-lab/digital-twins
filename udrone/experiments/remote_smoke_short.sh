#!/usr/bin/env bash
set -euo pipefail
CTR=digital-twin-aquatic
OUT=/root/log/coral_full_loop_smoke_20261128c
docker exec "$CTR" /bin/bash -c "
set +u
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash
set -u
export ROS_DOMAIN_ID=84
export GZ_PARTITION=aquatic
export UDRONE_THETA_FILE=/root/udrone_boat/behaviours/theta.json
mkdir -p $OUT
python3 -u /root/udrone_boat/experiments/mission_kiwanis_circle.py \
  --episode 0 --out $OUT --prefix episode --short --skip-ic-match \
  --diameter 20 --speed 0.5
echo smoke_rc=\$?
python3 /root/udrone_boat/experiments/print_summary.py $OUT/episode_00/summary.json || true
"
