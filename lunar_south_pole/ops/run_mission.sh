#!/bin/bash
# One south pole moonbase mission, as the supervisor runs it: restart the twin
# with the GUI and HUD (unless RESET=0), wait for both executors, then fly
# ros/moonbase_mission.py. The last line of output is its 'RESULT verdict json'.
#   ALT=20 RADIUS=65 POINTS=12 RESET=1 TAG=name run_mission.sh
#   (log /root/lunar_south_pole/runs/TAG.jsonl)
export ROS_DOMAIN_ID=${LUNAR_ROS_DOMAIN_ID:-32} GZ_PARTITION=lunar_south_pole
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source /root/ros2_ws/install/setup.bash
HOME_DIR=/root/lunar_south_pole
TAG=${TAG:-try}
mkdir -p "$HOME_DIR/runs"
if [ "${RESET:-1}" = 1 ]; then
  echo "STAGE reset"
  stop_lunar.sh > /dev/null
  sleep 2
  start_lunar.sh || { echo "RESULT failed {\"why\": \"start_lunar.sh failed\"}"; exit 1; }
fi
echo "STAGE wait"
WAIT_S=$([ "${RESET:-1}" = 1 ] && echo 150 || echo 10) python3 - <<'PY' || { echo 'RESULT failed {"why": "the executors are not up or the hopper is not latched on the rover"}'; exit 1; }
import json, os, sys, time
import rclpy
from std_msgs.msg import String
rclpy.init()
n = rclpy.create_node("mission_wait")
st = {}
n.create_subscription(String, "/rover/state", lambda m: st.__setitem__("rover", m.data), 10)
n.create_subscription(String, "/dreams/state", lambda m: st.__setitem__("hopper", json.loads(m.data)), 10)
t0 = time.time()
wait = float(os.environ["WAIT_S"])
while time.time() - t0 < wait:
    rclpy.spin_once(n, timeout_sec=0.2)
    h = st.get("hopper") or {}
    if "rover" in st and h.get("mode") == "docked" and str(h.get("pad", "")).startswith("attach"):
        sys.exit(0)
print(f"waited {wait:.0f} s for the hopper latched on the rover:", st, flush=True)
sys.exit(1)
PY
# PX4's estimators settle after the executors are up; moonbase_mission.py retries the takeoff anyway
[ "${RESET:-1}" = 1 ] && sleep 15
echo "STAGE fly"
cd "$HOME_DIR/ros" || exit 1
exec python3 "$HOME_DIR/ros/moonbase_mission.py" "$HOME_DIR/runs/$TAG.jsonl" \
  --alt "${ALT:-20}" --radius "${RADIUS:-65}" --points "${POINTS:-12}"
