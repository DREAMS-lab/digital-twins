#!/bin/bash
# Restart the twin with the GUI, fly one docking, print a summary, then leave the HUD publishing.
#   SPIN=10 VISION=1 APPROACH=0 SEED=n TAG=name DOCK_ARGS="--dither" run_dock.sh   (log: /root/moonfall/runs/TAG.jsonl)
# APPROACH=0 spawns the chaser at the hold point and skips the approach.
#   run_dock.sh --post-dock 10 1   # continue past capture, +X forward / +Z up in LVLH
post=()
wall_timeout=720
# DOCK_ARGS is the existing manual passthrough (e.g. campaigns). A supervised
# run takes its waypoint exclusively from the proposed argv, not the environment.
read -r -a legacy <<< "${DOCK_ARGS:-}"
extra=()
for ((i=0; i<${#legacy[@]}; i++)); do
  opt=${legacy[i]}
  if [[ $opt == --post-dock ]]; then
    if [[ ${MOONFALL_SUPERVISED:-} == 1 || $# != 0 || $((i+2)) -ge ${#legacy[@]} ]]; then
      echo "missing or conflicting post-dock offsets; use one --post-dock FORWARD_M UP_M" >&2
      exit 2
    fi
    set -- "$opt" "${legacy[i+1]}" "${legacy[i+2]}"
    ((i+=2))
  elif [[ ${opt%%=*} == --?* && --post-dock == "${opt%%=*}"* ]]; then
    echo "use the full --post-dock FORWARD_M UP_M option" >&2
    exit 2
  else
    extra+=("$opt")
  fi
done
if (( $# )); then
  if [[ $# != 3 || $1 != --post-dock ]] || ! python3 -c '
import math, sys
try:
    valid = all(math.isfinite(x) and x >= 0 for x in map(float, sys.argv[1:]))
except ValueError:
    valid = False
sys.exit(not valid)' "$2" "$3"; then
    echo "usage: run_dock.sh [--post-dock FORWARD_M UP_M] (finite, nonnegative metres)" >&2
    exit 2
  fi
  post=("$@")
  wall_timeout=960
fi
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
cd /root/moonfall/behaviours || exit 1
args=(--spin "$SPIN")
[[ -n ${VISION:-} ]] && args+=(--vision)
[[ ${APPROACH:-1} == 0 ]] && args+=(--no-approach)
[[ -n ${SEED:-} ]] && args+=(--seed "$SEED")
log="/root/moonfall/runs/$TAG.jsonl"
timeout -k 10 "$wall_timeout" python3 moonfall_dock.py "${args[@]}" "${extra[@]}" "${post[@]}" \
  --log "$log" 2>&1 | grep -v -E "WARN|terminate" | sed 's/^\[INFO\] \[[0-9.]*\] //'
controller_rc=${PIPESTATUS[0]}
python3 - "$log" <<'PY'
import json, sys
rows = [json.loads(l) for l in open(sys.argv[1])]
for r in rows[::50] + rows[-3:]:
    if r["stage"] in ("despin", "translate", "settle"):
        print(r["t"], r["stage"], *(f"{k}={r.get(k)}" for k in (
            "post_pos_err", "post_speed", "post_rate_dps", "post_truth_err", "post_displacement", "dock")))
        continue
    print(r["t"], r["stage"], "d", r["d"], "rho", r.get("rho"), "est", r.get("e_pos"), "truth", r["e_truth"],
          "eyaw", r.get("e_yaw"),
          "rate", r.get("rate_err"), "C", r["chaser_p"], "wz", r["station_wz"], r["chaser_wz"],
          "tags", r.get("tags"), "age", r.get("fix_age"), r["dock"])
PY
moonfall_hud.sh
exit "$controller_rc"
