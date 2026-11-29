#!/usr/bin/env bash
# Full-mission pilot (10 eps) then CEM gen 0 (N=4 short), restart between each.
# Run on dreamslab. Logs: container OUT_*, host HOST_*.
set -u
CTR=digital-twin-aquatic
PILOT_OUT=/root/log/coral_pilot_full_20261128
CEM_OUT=/root/log/coral_cem_full_g0_20261128
HOST_PILOT=/tmp/coral_pilot_full_20261128
HOST_CEM=/tmp/coral_cem_full_g0_20261128
LOG=/tmp/coral_pilot_cem_campaign.log
N_PILOT="${N_PILOT:-10}"
N_CEM="${N_CEM:-4}"
RESTART_TIMEOUT="${RESTART_TIMEOUT:-480}"

mkdir -p "$HOST_PILOT" "$HOST_CEM"
exec 9>/tmp/coral_pilot_cem.lock
if ! flock -n 9; then
  echo "CAMPAIGN_BUSY"
  exit 1
fi

# Append-only log (no process-substitution tee — that forked a second bash).
exec >>"$LOG" 2>&1
echo "CAMPAIGN_START $(date -Is) pilot=$N_PILOT cem=$N_CEM pid=$$"

ensure_coral() {
  docker exec "$CTR" bash -lc '
    pgrep -f "python3 -u /root/udrone_boat/behaviours/coral_behaviours.py" >/dev/null && exit 0
    nohup /usr/local/bin/coral_behaviours.sh >>/root/log/coral_behaviours.log 2>&1 &
    sleep 3
    pgrep -af "python3 -u /root/udrone_boat/behaviours/coral_behaviours.py" || exit 1
  '
}

wait_ready() {
  # Both PX4 up, latch attached, coral idle — up to ~3 min.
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
    simctl status | head -20
    exit 1
  '
}

safe_restart() {
  local tag="$1"
  local rc=0
  echo "RESTART $tag $(date -Is)"
  # Host campaign flock already serializes. Do NOT flock across simctl restart
  # inside the container: start_boat children inherit the lock FD and leave
  # /tmp/simctl_restart.lock held forever (RESTART_BUSY on every later attempt).
  docker exec "$CTR" bash -lc '
    for p in $(pgrep -f "/usr/local/bin/simctl restart" || true); do
      echo "kill_hung_restart $p"
      kill -9 "$p" 2>/dev/null || true
    done
    rm -f /root/.sim_hold /tmp/simctl_restart.lock
  ' || true
  timeout "$RESTART_TIMEOUT" docker exec "$CTR" simctl restart
  rc=$?
  if [[ $rc -ne 0 ]]; then
    echo "RESTART_FAIL $tag rc=$rc $(date -Is)"
    return 1
  fi
  ensure_coral || echo "CORAL_WARN $tag"
  wait_ready || echo "READY_WARN $tag"
  echo "RESTART_OK $tag $(date -Is)"
  return 0
}

fly_in() {
  # args: out_dir episode_idx prefix [extra mission args...]
  local out="$1" ep="$2" prefix="$3"
  shift 3
  local extra="$*"
  docker exec \
    -e ROS_DOMAIN_ID=84 \
    -e GZ_PARTITION=aquatic \
    -e DISPLAY=:1.0 \
    -e PYTHONUNBUFFERED=1 \
    -e UDRONE_THETA_FILE=/root/udrone_boat/behaviours/theta.json \
    -e UDRONE_RECORD_VIEWS=0 \
    "$CTR" \
    bash -lc "set +u; source /opt/ros/humble/setup.bash; source /root/ros2_ws/install/setup.bash; set -u; \
      python3 -u /root/udrone_boat/experiments/mission_kiwanis_circle.py \
        --episode $ep --out $out --prefix $prefix --skip-ic-match --no-record-views $extra"
}

snap() {
  local src="$1" dst="$2"
  rm -rf "$dst/tree"
  mkdir -p "$dst/tree"
  docker cp "$CTR:$src/." "$dst/tree/" || echo "COPY_FAIL $src"
}

# ---- deploy latest experiment scripts ----
docker exec "$CTR" mkdir -p /root/udrone_boat/experiments "$PILOT_OUT" "$CEM_OUT"
for f in mission_kiwanis_circle.py episode_view_recorder.py episode_rank.py \
         cem_prepare_gen.py cem_finalize_gen.py cem_full_mission.py \
         campaign_overlay_gif.py campaign_synced_gif.py print_summary.py theta.py; do
  if [[ -f /home/jdas/digital-twins/udrone/experiments/$f ]]; then
    docker cp "/home/jdas/digital-twins/udrone/experiments/$f" \
      "$CTR:/root/udrone_boat/experiments/$f" 2>/dev/null || true
  fi
  if [[ -f /home/jdas/digital-twins/udrone/behaviours/$f ]]; then
    docker cp "/home/jdas/digital-twins/udrone/behaviours/$f" \
      "$CTR:/root/udrone_boat/behaviours/$f" 2>/dev/null || true
  fi
done
# theta helpers live in behaviours
docker cp /home/jdas/digital-twins/udrone/behaviours/theta.py \
  "$CTR:/root/udrone_boat/behaviours/theta.py" || true
docker cp /home/jdas/digital-twins/udrone/behaviours/theta.json \
  "$CTR:/root/udrone_boat/behaviours/theta.json" || true

# ===================== PILOT =====================
echo "PILOT_BEGIN $(date -Is)"
docker exec "$CTR" bash -lc "cat > $PILOT_OUT/campaign.json <<EOF
{\"kind\":\"pilot_full_mission\",\"n\":$N_PILOT,\"speed_mps\":0.5,\"diameter_m\":20,\"note\":\"exploratory; not counted after lock\"}
EOF"

for n in $(seq 0 $((N_PILOT - 1))); do
  safe_restart "pilot-$n" || { echo "SKIP_PILOT $n"; continue; }
  echo "FLY_PILOT $n $(date -Is)"
  fly_in "$PILOT_OUT" "$n" episode \
    --diameter 20 --speed 0.5 --direction ccw \
    --id "pilot-$n" \
    || echo "PILOT_EXIT $n \$?"
  snap "$PILOT_OUT" "$HOST_PILOT"
  echo "SNAP_PILOT $n $(date -Is)"
done
echo "PILOT_DONE $(date -Is)"

# Pilot GIFs (best-effort)
python3 /home/jdas/digital-twins/udrone/experiments/campaign_overlay_gif.py \
  --root "$HOST_PILOT/tree" \
  --out /home/jdas/digital-twins/papers/coral-preprint/pilot_full_overlay.gif \
  --title "pilot full mission" --frames 90 --fps 12 --stride 20 || echo GIF_OVERLAY_FAIL
# Synced gif from first complete episode with views
first_ep=$(ls -d "$HOST_PILOT/tree"/episode_* 2>/dev/null | head -1 || true)
if [[ -n "$first_ep" && -d "$first_ep/views" ]]; then
  python3 /home/jdas/digital-twins/udrone/experiments/campaign_synced_gif.py \
    --episode "$first_ep" \
    --out /home/jdas/digital-twins/papers/coral-preprint/pilot_full_ep0_synced.gif \
    --title "pilot ep0 synced" --frames 72 --fps 10 --stride 8 --pane 320 \
    || echo GIF_SYNCED_FAIL
fi

# ===================== CEM GEN 0 =====================
echo "CEM_BEGIN $(date -Is)"
docker exec \
  -e UDRONE_BEHAVIOURS=/root/udrone_boat/behaviours \
  -e UDRONE_THETA_FILE=/root/udrone_boat/behaviours/theta.json \
  "$CTR" \
  bash -lc "set +u; source /opt/ros/humble/setup.bash; set -u; \
    python3 -u /root/udrone_boat/experiments/cem_prepare_gen.py \
      --out $CEM_OUT --n $N_CEM --seed 0 --generation 0 \
      --block rendezvous --short --diameter 20 --speed 0.5 --direction ccw"

for i in $(seq 0 $((N_CEM - 1))); do
  # Install this candidate's θ before restart so skills read it on spawn.
  docker exec "$CTR" bash -lc \
    "cp $CEM_OUT/candidate_$(printf '%02d' $i)_theta.json /root/udrone_boat/behaviours/theta.json"
  safe_restart "cem0-$i" || { echo "SKIP_CEM $i"; continue; }
  # Re-install θ after restart (start_boat may restore defaults).
  docker exec "$CTR" bash -lc \
    "cp $CEM_OUT/candidate_$(printf '%02d' $i)_theta.json /root/udrone_boat/behaviours/theta.json"
  echo "FLY_CEM $i $(date -Is)"
  fly_in "$CEM_OUT" "$i" candidate \
    --short --diameter 20 --speed 0.5 --direction ccw \
    --id "cem0-cand-$i" \
    || echo "CEM_EXIT $i \$?"
  snap "$CEM_OUT" "$HOST_CEM"
  echo "SNAP_CEM $i $(date -Is)"
done

docker exec \
  -e UDRONE_BEHAVIOURS=/root/udrone_boat/behaviours \
  -e UDRONE_THETA_FILE=/root/udrone_boat/behaviours/theta.json \
  "$CTR" \
  bash -lc "python3 -u /root/udrone_boat/experiments/cem_finalize_gen.py \
    --out $CEM_OUT --generation 0"
snap "$CEM_OUT" "$HOST_CEM"

python3 /home/jdas/digital-twins/udrone/experiments/campaign_overlay_gif.py \
  --root "$HOST_CEM/tree" \
  --out /home/jdas/digital-twins/papers/coral-preprint/cem_full_g0_overlay.gif \
  --title "CEM gen0 short rdv" --frames 90 --fps 12 --stride 10 || echo GIF_CEM_FAIL

echo "CAMPAIGN_DONE $(date -Is)"
echo "pilot=$HOST_PILOT cem=$HOST_CEM log=$LOG"
