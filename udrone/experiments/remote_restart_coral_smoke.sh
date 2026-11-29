#!/usr/bin/env bash
set -euo pipefail
CTR=digital-twin-aquatic

docker exec "$CTR" bash -lc '
set +e
pgrep -af coral | head -40
pgrep -af supervis | head -20
ls /etc/supervisor 2>/dev/null
ls /etc/supervisord.conf 2>/dev/null
ls /root/start*.sh /root/run*.sh 2>/dev/null
ls /opt/*/bin 2>/dev/null | head
# how was coral started before?
ps aux | head -5
ps aux | grep -E "coral|px4|gz |mav" | grep -v grep | head -40
'

echo "==== start coral_behaviours ===="
docker exec -d "$CTR" bash -lc '
set +u
source /opt/ros/humble/setup.bash 2>/dev/null || source /opt/ros/*/setup.bash
set -u
export ROS_DOMAIN_ID=84
export GZ_PARTITION=aquatic
cd /root/udrone_boat/behaviours
exec python3 -u coral_behaviours.py >>/tmp/coral_behaviours.log 2>&1
'
sleep 3
docker exec "$CTR" bash -lc 'pgrep -af coral_behaviours.py; tail -5 /tmp/coral_behaviours.log'

echo "==== smoke short episode ===="
OUT=/root/log/coral_full_loop_smoke_20261128
docker exec "$CTR" bash -lc "
set +u
source /opt/ros/humble/setup.bash 2>/dev/null || source /opt/ros/*/setup.bash
set -u
export ROS_DOMAIN_ID=84 GZ_PARTITION=aquatic
export UDRONE_THETA_FILE=/root/udrone_boat/behaviours/theta.json
mkdir -p $OUT
python3 - <<'PY'
import json, time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
rclpy.init()
n = Node('smoke_abort')
pub = n.create_publisher(String, '/coral/command', 10)
time.sleep(0.5)
pub.publish(String(data=json.dumps({'type':'abort','id':'smoke-abort','reason':'pre-smoke'})))
rclpy.spin_once(n, timeout_sec=0.5)
n.destroy_node(); rclpy.shutdown()
print('aborted')
PY
timeout 420 python3 -u /root/udrone_boat/experiments/mission_kiwanis_circle.py \
  --episode 0 --out $OUT --prefix episode --short --skip-ic-match \
  --diameter 20 --speed 0.5
echo smoke_rc=\$?
ls -la $OUT/episode_00/ || true
python3 - <<PY
import json, os
p = "$OUT/episode_00/summary.json"
if os.path.isfile(p):
    s = json.load(open(p))
    print({k: s.get(k) for k in ("result", "latched", "mission_s", "theta_sha256", "circle_id")})
    for step in s.get("steps") or []:
        print(" step", step.get("type"), "ok=", step.get("ok"), "why=", step.get("why"))
else:
    print("no summary")
PY
"
