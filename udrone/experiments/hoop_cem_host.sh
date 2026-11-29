#!/usr/bin/env bash
# Hoop-only episodes (mission variant hoop: detach, then search and pass) on
# aquatic, sim restart before every episode. Run on dreamslab.
#
#   MODE=smoke PHASES="0 15.71 31.42"   incumbent theta, one episode per circle phase
#   MODE=gen GEN=0 SEED=0 [N=8] [N_IC=4] [FROM_GEN=path/generation_XX.json]
#       one CEM generation over the hoop block; every candidate flies the same
#       circle phases (plan ics), then cem_finalize_gen ranks them paired.
#   MODE=paired CHAL=/root/log/.../challenger_genXX.json PHASES="..."
#       incumbent vs challenger on the same phases, order alternating per start;
#       episodes under OUT/incumbent/ic_YY and OUT/challenger/ic_YY.
set -uo pipefail
CTR=digital-twin-aquatic
MODE="${MODE:-smoke}"
STAMP="${STAMP:-$(date +%Y%m%d)}"
RESTART_TIMEOUT="${RESTART_TIMEOUT:-480}"
EXP=/root/udrone_boat/experiments
BEH=/root/udrone_boat/behaviours
THETA=$BEH/theta.json

if [[ "$MODE" == smoke ]]; then
  OUT="${OUT:-/root/log/coral_hoop_smoke_$STAMP}"
elif [[ "$MODE" == paired ]]; then
  OUT="${OUT:-/root/log/coral_hoop_paired_$STAMP}"
else
  GEN="${GEN:-0}"
  OUT="${OUT:-/root/log/coral_hoop_cem_$STAMP}"
fi
HOST="${HOST_OUT:-/tmp/$(basename "$OUT")}"
LOG="${LOG:-/tmp/$(basename "$OUT").log}"

exec 9>/tmp/coral_pilot_cem.lock
if ! flock -n 9; then
  echo "CAMPAIGN_BUSY"
  exit 1
fi
exec >>"$LOG" 2>&1
echo "HOOP_START $(date -Is) mode=$MODE out=$OUT pid=$$"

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

# Never flock inside the container across simctl restart: the sim inherits the fd.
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

fly() {
  # args: out_dir ic_index phase_s id
  docker exec \
    -e ROS_DOMAIN_ID=84 -e GZ_PARTITION=aquatic -e DISPLAY=:1.0 -e PYTHONUNBUFFERED=1 \
    -e UDRONE_THETA_FILE=$THETA -e UDRONE_RECORD_VIEWS=0 \
    "$CTR" \
    bash -lc "set +u; source /opt/ros/humble/setup.bash; source /root/ros2_ws/install/setup.bash; set -u; \
      python3 -u $EXP/mission_kiwanis_circle.py \
        --variant hoop --ic-phase-s $3 --episode $2 --out $1 --prefix ic \
        --skip-ic-match --no-record-views --id $4" \
    || echo "FLY_EXIT $4"
}

snap() {
  rm -rf "$HOST"; mkdir -p "$HOST"
  docker cp "$CTR:$OUT/." "$HOST/" || echo "COPY_FAIL"
}

py() {
  docker exec -e UDRONE_BEHAVIOURS=$BEH -e UDRONE_THETA_FILE=$THETA "$CTR" \
    bash -lc "set +u; source /opt/ros/humble/setup.bash; set -u; python3 -u $*"
}

docker exec "$CTR" mkdir -p "$OUT"

if [[ "$MODE" == smoke ]]; then
  PHASES="${PHASES:-0 15.71 31.42}"
  docker exec "$CTR" bash -lc "cd $BEH && python3 skill_registry.py install"
  j=0
  for ph in $PHASES; do
    safe_restart "smoke-$j" || { echo "SKIP $j"; j=$((j + 1)); continue; }
    docker exec "$CTR" bash -lc "cd $BEH && python3 skill_registry.py install >/dev/null"
    echo "FLY smoke ic=$j phase=$ph $(date -Is)"
    fly "$OUT" "$j" "$ph" "hoop-smoke-$j"
    snap
    j=$((j + 1))
  done
  echo "HOOP_DONE $(date -Is) host=$HOST"
  exit 0
fi

if [[ "$MODE" == paired ]]; then
  : "${CHAL:?CHAL=challenger theta path in the container}"
  : "${PHASES:?PHASES=space-separated circle phases (s)}"
  docker exec "$CTR" bash -lc "mkdir -p $OUT && cp $CHAL $OUT/challenger_theta.json && \
    cd $BEH && python3 skill_registry.py install --path $OUT/incumbent_theta.json"
  install_arm() {
    docker exec "$CTR" cp "$OUT/${1}_theta.json" "$THETA"
  }
  j=0
  for ph in $PHASES; do
    if (( j % 2 == 0 )); then arms="incumbent challenger"; else arms="challenger incumbent"; fi
    for arm in $arms; do
      install_arm "$arm"
      safe_restart "paired-$arm-$j" || { echo "SKIP $arm $j"; continue; }
      install_arm "$arm"
      echo "FLY paired arm=$arm ic=$j phase=$ph $(date -Is)"
      fly "$OUT/$arm" "$j" "$ph" "hoop-paired-$arm-$j"
    done
    snap
    j=$((j + 1))
  done
  docker exec "$CTR" bash -lc "cd $BEH && python3 skill_registry.py install >/dev/null"
  echo "HOOP_DONE $(date -Is) host=$HOST"
  exit 0
fi

# ---- one CEM generation over the hoop block ----
SEED="${SEED:-$GEN}"
PREP="--out $OUT --seed $SEED --generation $GEN --block hoop"
[[ -n "${N:-}" ]] && PREP="$PREP --n $N"
[[ -n "${N_IC:-}" ]] && PREP="$PREP --n-ic $N_IC"
[[ -n "${FROM_GEN:-}" ]] && PREP="$PREP --from-gen $FROM_GEN"
py "$EXP/cem_prepare_gen.py $PREP" || { echo "PREPARE_FAIL"; exit 1; }
G=$(printf '%02d' "$GEN")
mapfile -t PH < <(docker exec "$CTR" cat "$OUT/ics_gen$G.txt")
NC=$(docker exec "$CTR" bash -lc "ls $OUT/candidate_*_theta.json | wc -l")
echo "GEN $GEN candidates=$NC ics=${PH[*]}"

for i in $(seq 0 $((NC - 1))); do
  I=$(printf '%02d' "$i")
  for j in "${!PH[@]}"; do
    docker exec "$CTR" cp "$OUT/candidate_${I}_theta.json" "$THETA"
    safe_restart "g$G-c$I-ic$j" || { echo "SKIP c$I ic$j"; continue; }
    docker exec "$CTR" cp "$OUT/candidate_${I}_theta.json" "$THETA"
    echo "FLY g$G cand=$I ic=$j phase=${PH[$j]} $(date -Is)"
    fly "$OUT/candidate_$I" "$j" "${PH[$j]}" "hoop-g$G-c$I-ic$j"
  done
  snap
done

py "$EXP/cem_finalize_gen.py --out $OUT --generation $GEN" || echo "FINALIZE_FAIL"
snap
echo "HOOP_DONE $(date -Is) host=$HOST"
