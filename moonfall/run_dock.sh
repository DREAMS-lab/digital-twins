#!/bin/bash
# Restart the twin with the GUI, fly one docking, print a summary, then leave the HUD publishing.
#   SPIN=10 VISION=1 APPROACH=0 SEED=n TAG=name DOCK_ARGS="--dither" run_dock.sh   (log: /root/moonfall/runs/TAG.jsonl)
# APPROACH=0 spawns the chaser at the hold point and skips the approach.
export GZ_PARTITION=moonfall ROS_DOMAIN_ID=63
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash
SPIN=${SPIN:-10}
TAG=${TAG:-try}
pkill -f '[m]oonfall_dock.py --hud-only'
sleep 2
pkill -9 -f '[m]oonfall_dock.py --hud-only'
stop_moonfall.sh > /dev/null
if [ "${APPROACH:-1}" = 0 ]; then
  export MOONFALL_CHASER_POSE=0,0,-1.5
fi
start_moonfall.sh --gui
sleep 35
mkdir -p /root/moonfall/runs
cd /root/moonfall/behaviours
timeout -k 10 720 python3 moonfall_dock.py --spin "$SPIN" ${VISION:+--vision} \
  $([ "${APPROACH:-1}" = 0 ] && echo --no-approach) ${SEED:+--seed $SEED} ${DOCK_ARGS:-} --log /root/moonfall/runs/$TAG.jsonl 2>&1 | grep -v -E "WARN|terminate" | sed 's/^\[INFO\] \[[0-9.]*\] //'
python3 - /root/moonfall/runs/$TAG.jsonl <<'PY'
import json, sys
rows = [json.loads(l) for l in open(sys.argv[1])]
for r in rows[::50] + rows[-3:]:
    print(r["t"], r["stage"], "d", r["d"], "rho", r.get("rho"), "est", r.get("e_pos"), "truth", r["e_truth"],
          "eyaw", r.get("e_yaw"),
          "rate", r.get("rate_err"), "C", r["chaser_p"], "wz", r["station_wz"], r["chaser_wz"],
          "tags", r.get("tags"), "age", r.get("fix_age"), r["dock"])
PY
moonfall_hud.sh
