#!/usr/bin/env bash
set -euo pipefail
CTR=digital-twin-aquatic
STAGE=/tmp/coral_views_stage
rm -rf "$STAGE"
mkdir -p "$STAGE"
tar -xf /tmp/coral_views.tar -C "$STAGE"
cp -a "$STAGE/experiments/." /home/jdas/digital-twins/udrone/experiments/
docker exec "$CTR" mkdir -p /root/udrone_boat/experiments
for f in episode_view_recorder.py campaign_synced_gif.py mission_kiwanis_circle.py \
         campaign_overlay_gif.py print_summary.py; do
  docker cp "/home/jdas/digital-twins/udrone/experiments/$f" \
    "$CTR:/root/udrone_boat/experiments/$f"
  echo "cp $f"
done

echo "=== recorder smoke 4s ==="
docker exec "$CTR" bash -lc '
export DISPLAY=:1.0
python3 /root/udrone_boat/experiments/episode_view_recorder.py \
  --out /tmp/view_recorder_smoke --seconds 4 --hz 2
ls -la /tmp/view_recorder_smoke/gz /tmp/view_recorder_smoke/hud | head
'

echo "=== short episode with views ==="
OUT=/root/log/coral_views_smoke_20261128
docker exec "$CTR" bash -lc "
set +u
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash
set -u
export ROS_DOMAIN_ID=84 GZ_PARTITION=aquatic DISPLAY=:1.0
export UDRONE_THETA_FILE=/root/udrone_boat/behaviours/theta.json
export UDRONE_RECORD_VIEWS=1
mkdir -p $OUT
pgrep -a python3 | grep coral_behaviours || (nohup /usr/local/bin/coral_behaviours.sh >>/root/log/coral_behaviours.log 2>&1 & sleep 3)
timeout 420 python3 -u /root/udrone_boat/experiments/mission_kiwanis_circle.py \
  --episode 0 --out $OUT --prefix episode --short --skip-ic-match \
  --record-views --view-hz 2
python3 /root/udrone_boat/experiments/print_summary.py $OUT/episode_00/summary.json || true
ls $OUT/episode_00/views/manifest.csv || true
ls $OUT/episode_00/views/gz | head
wc -l $OUT/episode_00/views/manifest.csv || true
"

echo "=== synced gif ==="
HOST=/tmp/coral_views_smoke_20261128
rm -rf "$HOST"
mkdir -p "$HOST"
docker cp "$CTR:$OUT/." "$HOST/"
python3 /home/jdas/digital-twins/udrone/experiments/campaign_synced_gif.py \
  --episode "$HOST/episode_00" \
  --out /home/jdas/digital-twins/papers/coral-preprint/full_loop_synced.gif \
  --title "full-loop short smoke synced" \
  --frames 48 --fps 10 --stride 2 --pane 320
ls -la /home/jdas/digital-twins/papers/coral-preprint/full_loop_synced.gif
