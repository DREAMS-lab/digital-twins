#!/usr/bin/env bash
set -euo pipefail
CTR=digital-twin-aquatic

echo "==== restart ===="
# Two separate docker execs so the kill pattern cannot match this shell text mid-flight.
docker exec "$CTR" bash -lc 'pgrep -af "python3 -u .*/coral_behaviours.py" || true'
docker exec "$CTR" bash -lc 'pkill -f "python3 -u .*/coral_behaviours.py" || true; sleep 1; pgrep -af "python3 -u .*/coral_behaviours.py" || echo none'
docker exec -d "$CTR" bash -lc 'mkdir -p /root/log; nohup /usr/local/bin/coral_behaviours.sh >>/root/log/coral_behaviours.log 2>&1 &'
sleep 4
docker exec "$CTR" bash -lc 'pgrep -af "python3 -u .*/coral_behaviours.py" || echo NOT_RUNNING; tail -12 /root/log/coral_behaviours.log'

echo "==== smoke ===="
OUT=/root/log/coral_full_loop_smoke_20261128c
docker exec "$CTR" env OUT="$OUT" bash -lc '
set +u
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash
set -u
export ROS_DOMAIN_ID=84 GZ_PARTITION=aquatic
export UDRONE_THETA_FILE=/root/udrone_boat/behaviours/theta.json
mkdir -p "$OUT"
python3 - <<PY
import json, time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
rclpy.init()
n = Node("smoke_abort")
pub = n.create_publisher(String, "/coral/command", 10)
st = {"ok": False}
def on_st(m):
    import json as J
    try:
        st["data"] = J.loads(m.data); st["ok"] = True
    except Exception:
        pass
n.create_subscription(String, "/coral/status", on_st, 10)
t0 = time.time()
while time.time() - t0 < 20 and not st["ok"]:
    rclpy.spin_once(n, timeout_sec=0.2)
print("status", st.get("data"))
pub.publish(String(data=json.dumps({"type":"abort","id":"smoke-abort4","reason":"pre-smoke"})))
rclpy.spin_once(n, timeout_sec=0.5)
n.destroy_node(); rclpy.shutdown()
PY
timeout 420 python3 -u /root/udrone_boat/experiments/mission_kiwanis_circle.py \
  --episode 0 --out "$OUT" --prefix episode --short --skip-ic-match \
  --diameter 20 --speed 0.5
echo smoke_rc=$?
python3 - <<PY
import json, os
p = os.environ["OUT"] + "/episode_00/summary.json"
print("summary_exists", os.path.isfile(p))
if os.path.isfile(p):
    s = json.load(open(p))
    print("result", s.get("result"), "latched", s.get("latched"), "mission_s", s.get("mission_s"))
    print("theta", s.get("theta_sha256"))
    print("circle_id", s.get("circle_id"))
    for step in s.get("steps") or []:
        print(" step", step.get("type"), "ok=", step.get("ok"), "why=", step.get("why"))
PY
'
