#!/bin/bash
# Restart the twin with the GUI, fly one docking, print a summary, then leave the HUD publishing.
#   SPIN=10 VISION=1 TAG=name run_dock.sh   (log: /root/moonfall/runs/TAG.jsonl)
export GZ_PARTITION=moonfall ROS_DOMAIN_ID=63
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash
SPIN=${SPIN:-10}
TAG=${TAG:-try}
pkill -f '[m]oonfall_dock.py --hud-only'
sleep 2
pkill -9 -f '[m]oonfall_dock.py --hud-only'
stop_moonfall.sh > /dev/null
start_moonfall.sh --gui
sleep 35
mkdir -p /root/moonfall/runs
cd /root/moonfall/behaviours
timeout 400 python3 moonfall_dock.py --spin "$SPIN" ${VISION:+--vision} --log /root/moonfall/runs/$TAG.jsonl 2>&1 | grep -v -E "WARN|terminate" | sed 's/^\[INFO\] \[[0-9.]*\] //'
python3 - /root/moonfall/runs/$TAG.jsonl <<'PY'
import json, sys
rows = [json.loads(l) for l in open(sys.argv[1])]
for r in rows[::50] + rows[-3:]:
    print(r["t"], r["stage"], "d", r["d"], "est", r.get("e_pos"), "truth", r["e_truth"], "eyaw", r.get("e_yaw"),
          "rate", r.get("rate_err"), "C", r["chaser_p"], "wz", r["station_wz"], r["chaser_wz"],
          "tags", r.get("tags"), "age", r.get("fix_age"), r["dock"])
PY
cd /root/moonfall/behaviours
setsid nohup python3 moonfall_dock.py --hud-only > /root/log/hud_only.log 2>&1 < /dev/null &
