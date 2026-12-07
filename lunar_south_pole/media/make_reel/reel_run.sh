#!/bin/bash
# Record one moonbase mission for the reel, flown through the supervisor as the chat would
# ("execute south pole moonbase mission", reset included). Run in the twin from this directory:
#   bash reel_run.sh [OUT_DIR]      (default /tmp/reel_frames; then compose.py on the host)
export GZ_PARTITION=lunar_south_pole ROS_DOMAIN_ID=${LUNAR_ROS_DOMAIN_ID:-32} DISPLAY=:1
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
cd "$(dirname "$0")" || exit 1
OUT=${1:-/tmp/reel_frames}
rm -rf "$OUT" /tmp/reel_stop
python3 reel_rec.py "$OUT" > /tmp/reel_rec.log 2>&1 &
REC=$!
python3 - <<'PY'
import json, time, rclpy
from std_msgs.msg import String
rclpy.init()
n = rclpy.create_node("reel_cmd")
pub = n.create_publisher(String, "/southpole/mission_supervisor/operator_command", 10)
t0 = time.time()
while pub.get_subscription_count() == 0 and time.time() - t0 < 10:
    rclpy.spin_once(n, timeout_sec=0.2)
pub.publish(String(data=json.dumps({"type": "instruction", "id": f"reel-{int(t0)}", "source": "reel",
                                    "text": "execute south pole moonbase mission"})))
time.sleep(1.0)
PY
wait $REC
tail -3 /tmp/reel_rec.log
find "$OUT" -name 'gui_*' | wc -l
