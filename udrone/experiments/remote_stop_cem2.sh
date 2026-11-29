#!/usr/bin/env bash
CTR=digital-twin-aquatic
cat >/tmp/stop_inner.sh <<'EOF'
for p in $(pgrep -f "^python3 -u /root/udrone_boat/experiments/" || true); do
  echo "kill $p $(ps -o args= -p $p | cut -c1-90)"; kill "$p" 2>/dev/null || true
done
for p in $(pgrep -f "^/bin/bash /usr/local/bin/simctl restart" || true); do kill "$p" 2>/dev/null || true; done
sleep 3
set +u; source /opt/ros/humble/setup.bash; source /root/ros2_ws/install/setup.bash; set -u
export ROS_DOMAIN_ID=84
python3 - <<'PY'
import json, time, rclpy
from std_msgs.msg import String
rclpy.init()
n = rclpy.create_node("stop_cem")
pub = n.create_publisher(String, "/coral/command", 10)
time.sleep(1.5)
for _ in range(3):
    pub.publish(String(data=json.dumps({"type": "abort", "id": "stop-cem"})))
    time.sleep(0.3)
n.destroy_node(); rclpy.shutdown()
print("abort sent")
PY
cd /root/udrone_boat/behaviours && python3 skill_registry.py install
sleep 4
echo "status: $(timeout 4 ros2 topic echo /coral/status --once 2>/dev/null | sed -n 's/.*data: //p' | cut -c1-220)"
pgrep -af "^python3 -u /root/udrone_boat/(experiments|behaviours/run_)" || echo "no drivers or skill runners"
EOF
docker cp /tmp/stop_inner.sh $CTR:/tmp/stop_inner.sh
docker exec $CTR bash /tmp/stop_inner.sh
echo "== host"
pgrep -af "hoop_cem_host|pilot_then_cem|noise_floor" | grep -v pgrep || echo "no host runners"
exit 0
