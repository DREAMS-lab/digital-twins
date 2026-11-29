#!/usr/bin/env bash
set -euo pipefail
CTR=digital-twin-aquatic
docker exec "$CTR" bash -lc '
echo DISPLAY=$DISPLAY
ls -la /tmp/xudrone_hud.jpg 2>/dev/null || echo no_hud_jpg
# ROS image topics
set +u; source /opt/ros/humble/setup.bash; source /root/ros2_ws/install/setup.bash; set -u
export ROS_DOMAIN_ID=84
timeout 3 ros2 topic list 2>/dev/null | grep -iE "hud|image|camera|gui" | head -40 || true
echo --- gz ---
export GZ_PARTITION=aquatic
timeout 3 gz topic -l 2>/dev/null | grep -iE "image|camera|gui|scene" | head -40 || true
echo --- tools ---
which import scrot ffmpeg xwd xdotool 2>/dev/null || true
ls /usr/bin/import /usr/bin/scrot /usr/bin/ffmpeg 2>/dev/null || true
'
