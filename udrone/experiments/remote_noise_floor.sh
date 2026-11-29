#!/usr/bin/env bash
# Noise floor: incumbent theta, short episode (detach + circle || rendezvous), N reps.
set -uo pipefail
CTR=digital-twin-aquatic
OUT="${OUT:-/root/log/coral_noise_short_20261128}"
HOST="${HOST_OUT:-/tmp/$(basename "$OUT")}"
LOG="${LOG:-/tmp/coral_noise_short.log}"
N="${N:-5}"
SHORT_FLAG="--short"
[[ "${SHORT:-1}" == "0" ]] && SHORT_FLAG=""
RESTART_TIMEOUT="${RESTART_TIMEOUT:-480}"

exec 9>/tmp/coral_pilot_cem.lock
if ! flock -n 9; then
  echo "CAMPAIGN_BUSY"
  exit 1
fi
exec >>"$LOG" 2>&1
echo "NOISE_START $(date -Is) n=$N pid=$$"

ensure_coral() {
  docker exec "$CTR" bash -lc '
    pgrep -f "python3 -u /root/udrone_boat/behaviours/coral_behaviours.py" >/dev/null && exit 0
    nohup /usr/local/bin/coral_behaviours.sh >>/root/log/coral_behaviours.log 2>&1 &
    sleep 3
    pgrep -af "python3 -u /root/udrone_boat/behaviours/coral_behaviours.py" || exit 1
  '
}

wait_ready() {
  docker exec "$CTR" bash -lc '
    set +u; source /opt/ros/humble/setup.bash; source /root/ros2_ws/install/setup.bash; set -u
    export ROS_DOMAIN_ID=84
    for i in $(seq 1 36); do
      st=$(timeout 3 ros2 topic echo /coral/status --once 2>/dev/null | sed -n "s/.*data: //p" | head -1)
      px0=$(pgrep -x px4 | wc -l)
      if echo "$st" | grep -q "attached" && echo "$st" | grep -q "\"busy\": false" && [ "$px0" -ge 2 ]; then
        echo "READY i=$i px4=$px0"
        exit 0
      fi
      sleep 5
    done
    echo "NOT_READY st=$st px4=$px0"
    exit 1
  '
}

safe_restart() {
  local tag="$1"
  echo "RESTART $tag $(date -Is)"
  docker exec "$CTR" bash -lc '
    for p in $(pgrep -f "/usr/local/bin/simctl restart" || true); do kill -9 "$p" 2>/dev/null || true; done
    rm -f /root/.sim_hold
  ' || true
  timeout "$RESTART_TIMEOUT" docker exec "$CTR" simctl restart
  local rc=$?
  if [[ $rc -ne 0 ]]; then
    echo "RESTART_FAIL $tag rc=$rc $(date -Is)"
    return 1
  fi
  ensure_coral || echo "CORAL_WARN $tag"
  wait_ready || echo "READY_WARN $tag"
  echo "RESTART_OK $tag $(date -Is)"
}

docker exec "$CTR" bash -lc "mkdir -p $OUT; cd /root/udrone_boat/behaviours && python3 skill_registry.py install"

for i in $(seq 0 $((N - 1))); do
  safe_restart "noise-$i" || { echo "SKIP_NOISE $i"; continue; }
  echo "FLY_NOISE $i $(date -Is)"
  docker exec \
    -e ROS_DOMAIN_ID=84 -e GZ_PARTITION=aquatic -e DISPLAY=:1.0 -e PYTHONUNBUFFERED=1 \
    -e UDRONE_THETA_FILE=/root/udrone_boat/behaviours/theta.json \
    -e UDRONE_RECORD_VIEWS=0 \
    "$CTR" \
    bash -lc "set +u; source /opt/ros/humble/setup.bash; source /root/ros2_ws/install/setup.bash; set -u; \
      python3 -u /root/udrone_boat/experiments/mission_kiwanis_circle.py \
        --episode $i --out $OUT --prefix rep --skip-ic-match --no-record-views \
        $SHORT_FLAG --id noise-$i" \
    || echo "NOISE_EXIT $i"
done

rm -rf "$HOST"; mkdir -p "$HOST"
docker cp "$CTR:$OUT/." "$HOST/" || echo "COPY_FAIL"
echo "NOISE_DONE $(date -Is)"
