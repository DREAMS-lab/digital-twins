#!/usr/bin/env bash
# Deploy full-paper-loop bits into digital-twin-aquatic and smoke-test.
set -euo pipefail
ROOT="${1:-$HOME/digital-twins}"
CTR="${CTR:-digital-twin-aquatic}"
BEH_SRC="$ROOT/udrone/behaviours"
EXP_SRC="$ROOT/udrone/experiments"
BEH_DST="/root/udrone_boat/behaviours"
EXP_DST="/root/udrone_boat/experiments"

echo "=== offline tests on host ==="
python3 "$BEH_SRC/test_theta.py"
python3 -c "
import sys
sys.path.insert(0, '$EXP_SRC')
import episode_rank as er
assert er.sign_test_p(15,20) < 0.05
assert er.sign_test_p(14,20) > 0.05
print('episode_rank ok')
"

echo "=== docker cp behaviours + experiments ==="
docker exec "$CTR" mkdir -p "$BEH_DST" "$EXP_DST"
for f in theta.py theta.json run_rendezvous.py run_hoop.py run_approach_tag.py \
         coral_behaviours.py coral_learn_pub.py test_theta.py; do
  if [[ -f "$BEH_SRC/$f" ]]; then
    docker cp "$BEH_SRC/$f" "$CTR:$BEH_DST/$f"
    echo "  beh $f"
  fi
done
for f in mission_kiwanis_circle.py cem_full_mission.py promote_paired.py \
         episode_rank.py campaign_overlay_gif.py cem_rdv_gazebo.py \
         test_boat_circle.py; do
  if [[ -f "$EXP_SRC/$f" ]]; then
    docker cp "$EXP_SRC/$f" "$CTR:$EXP_DST/$f"
    echo "  exp $f"
  fi
done

echo "=== in-container syntax / theta ==="
docker exec "$CTR" bash -lc "
set +u
source /opt/ros/*/setup.bash 2>/dev/null || true
set -u
cd $BEH_DST && python3 test_theta.py
python3 -m py_compile $BEH_DST/run_rendezvous.py $BEH_DST/coral_behaviours.py \
  $EXP_DST/mission_kiwanis_circle.py $EXP_DST/cem_full_mission.py \
  $EXP_DST/promote_paired.py $EXP_DST/episode_rank.py
echo compile_ok
"

echo "=== restart coral_behaviours so θ wiring is live ==="
docker exec "$CTR" bash -lc '
pkill -f coral_behaviours.py || true
sleep 1
# supervisor / entrypoint usually respawns; if not, start manually
if ! pgrep -f coral_behaviours.py >/dev/null; then
  set +u; source /opt/ros/*/setup.bash; set -u
  export ROS_DOMAIN_ID=84 GZ_PARTITION=aquatic
  nohup python3 -u /root/udrone_boat/behaviours/coral_behaviours.py \
    >/tmp/coral_behaviours.log 2>&1 &
  sleep 2
fi
pgrep -af coral_behaviours.py | head -3
'

echo "=== smoke: abort leftovers, dump θ, one short episode ==="
OUT="/root/log/coral_full_loop_smoke_$(date +%Y%m%d)"
docker exec "$CTR" bash -lc "
set +u; source /opt/ros/*/setup.bash; set -u
export ROS_DOMAIN_ID=84 GZ_PARTITION=aquatic
export UDRONE_THETA_FILE=$BEH_DST/theta.json
mkdir -p $OUT
# publish abort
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
# short concurrent episode (may need attached nest — if IC fails, report)
timeout 420 python3 -u $EXP_DST/mission_kiwanis_circle.py \
  --episode 0 --out $OUT --prefix episode --short --skip-ic-match \
  --diameter 20 --speed 0.5 || true
ls -la $OUT/episode_00/ 2>/dev/null || ls -la $OUT || true
if [[ -f $OUT/episode_00/summary.json ]]; then
  python3 -c \"import json; s=json.load(open('$OUT/episode_00/summary.json')); print({k:s.get(k) for k in ('result','latched','mission_s','theta_sha256','circle_id')})\"
fi
"
echo "DONE deploy_full_loop"
