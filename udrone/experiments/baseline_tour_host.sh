#!/bin/bash
# Ten Kiwanis tours from one restarted nest. Run this on dreamslab.
# Each trial: simctl restart, then baseline_tour.py inside digital-twin-aquatic.
# Copies the log tree to /tmp/coral_baseline_20261128 after every trial.
set -u
CTR=digital-twin-aquatic
OUT=/root/log/coral_baseline_20261128
HOST_OUT=/tmp/coral_baseline_20261128
SRC=/tmp/coral_baseline/baseline_tour.py
WAIT=/tmp/coral_baseline/baseline_wait_nest.py

mkdir -p "$HOST_OUT"
exec 9>/tmp/coral_baseline.lock
if ! flock -n 9; then
  echo "CAMPAIGN_BUSY"
  exit 1
fi

docker exec "$CTR" mkdir -p "$OUT"
docker cp "$SRC" "$CTR:$OUT/baseline_tour.py"
docker cp "$WAIT" "$CTR:$OUT/baseline_wait_nest.py"

echo "WAIT_NEST $(date -Is)"
if ! docker exec \
  -e ROS_DOMAIN_ID=84 \
  -e GZ_PARTITION=aquatic \
  -e PYTHONUNBUFFERED=1 \
  "$CTR" \
  bash -lc "source /opt/ros/humble/setup.bash && { source /root/ros2_ws/install/setup.bash || true; } && python3 -u $OUT/baseline_wait_nest.py"; then
  echo "STILL_BUSY $(date -Is)"
  exit 3
fi

for n in 1 2 3 4 5 6 7 8 9 10; do
  echo "RESTART $n $(date -Is)"
  if ! docker exec "$CTR" simctl restart; then
    echo "RESTART_FAIL $n"
    continue
  fi
  echo "FLY $n $(date -Is)"
  docker exec \
    -e ROS_DOMAIN_ID=84 \
    -e GZ_PARTITION=aquatic \
    -e PYTHONUNBUFFERED=1 \
    "$CTR" \
    bash -lc "source /opt/ros/humble/setup.bash && { source /root/ros2_ws/install/setup.bash || true; } && python3 -u $OUT/baseline_tour.py --trial $n --out $OUT" \
    || echo "TRIAL_EXIT $n $?"
  rm -rf "$HOST_OUT/tree"
  mkdir -p "$HOST_OUT/tree"
  docker cp "$CTR:$OUT/." "$HOST_OUT/tree/" || echo "COPY_FAIL $n"
  echo "SNAP $n $(date -Is)"
done
echo "CAMPAIGN_DONE $(date -Is)"
