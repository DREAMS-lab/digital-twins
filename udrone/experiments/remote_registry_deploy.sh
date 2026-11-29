#!/usr/bin/env bash
# Deploy the registry + refactored behaviours/experiments to aquatic and to the
# dreamslab digital-twins checkout (campaign runners copy from there).
# Backs up what it replaces; restarts coral_behaviours only.
set -euo pipefail
CTR=digital-twin-aquatic
SRC=/tmp/regtest_src/udrone
HOSTREPO=/home/jdas/digital-twins/udrone
STAMP=$(date +%Y%m%d_%H%M%S)
BK=/root/log/registry_deploy_backup_$STAMP

BEH_FILES="skill_registry.py theta.py coral_behaviours.py run_hoop.py test_skill_registry.py test_theta.py"
EXP_FILES="mission_kiwanis_circle.py cem_prepare_gen.py cem_finalize_gen.py promote_paired.py episode_rank.py"

if pgrep -af "pilot_then_cem_host|remote_resume_pilot_cem|remote_noise_floor|hoop_cem_host|mission_kiwanis_circle" | grep -v pgrep; then
  echo "CAMPAIGN_RUNNING; not deploying"; exit 1
fi
find "$SRC" -type f \( -name '*.py' -o -name '*.yaml' -o -name '*.sh' -o -name '*.json' \) -exec sed -i 's/\r$//' {} +

echo "== backup to $BK =="
docker exec "$CTR" bash -lc "
  mkdir -p $BK/behaviours $BK/experiments
  cd /root/udrone_boat
  cp -a behaviours/coral_behaviours.py behaviours/run_hoop.py behaviours/theta.py behaviours/theta.json $BK/behaviours/
  for f in $EXP_FILES; do
    [ -f experiments/\$f ] && cp -a experiments/\$f $BK/experiments/ || true
  done
  [ -d registry ] && cp -a registry $BK/ || true
"

echo "== container =="
docker exec "$CTR" mkdir -p /root/udrone_boat/registry
docker cp "$SRC/registry/." "$CTR:/root/udrone_boat/registry/"
for f in $BEH_FILES; do
  docker cp "$SRC/behaviours/$f" "$CTR:/root/udrone_boat/behaviours/$f"
done
for f in $EXP_FILES; do
  docker cp "$SRC/experiments/$f" "$CTR:/root/udrone_boat/experiments/$f"
done

echo "== host checkout =="
mkdir -p "$HOSTREPO/registry"
cp -a "$SRC/registry/." "$HOSTREPO/registry/"
for f in $BEH_FILES theta.json; do
  cp "$SRC/behaviours/$f" "$HOSTREPO/behaviours/$f"
done
for f in $EXP_FILES hoop_cem_host.sh; do
  [ -f "$SRC/experiments/$f" ] && cp "$SRC/experiments/$f" "$HOSTREPO/experiments/$f"
done

echo "== tests in place + install incumbent =="
docker exec "$CTR" bash -lc "
  set -e; cd /root/udrone_boat/behaviours
  python3 test_theta.py && python3 test_skill_registry.py
  python3 skill_registry.py install
  python3 skill_registry.py check | grep -E 'incumbent_version|mission_id'
"

echo "== restart coral_behaviours =="
docker exec "$CTR" bash -lc '
  for p in $(pgrep -f "^python3 -u /root/udrone_boat/behaviours/coral_behaviours.py" || true); do
    echo "stop $p"; kill "$p" || true
  done
  sleep 3
  if ! pgrep -f "^python3 -u /root/udrone_boat/behaviours/coral_behaviours.py" >/dev/null; then
    nohup /usr/local/bin/coral_behaviours.sh >>/root/log/coral_behaviours.log 2>&1 &
  fi
  sleep 8
  pgrep -af "^python3 -u /root/udrone_boat/behaviours/coral_behaviours.py"
  grep -a "skill registry" /root/log/coral_behaviours.log | tail -1
'
echo "DEPLOY_DONE backup=$BK"
