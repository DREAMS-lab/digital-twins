#!/usr/bin/env bash
# Targeted deploy: dock retry (coral_behaviours.py + skills.yaml) and the paired
# hoop runner. Refuses while a campaign runs.
set -euo pipefail
CTR=digital-twin-aquatic
D=/tmp/dockfix
SRC=/tmp/regtest_src/udrone
HOSTREPO=/home/jdas/digital-twins/udrone
BK=/root/log/dockfix_backup_$(date +%Y%m%d_%H%M%S)

if pgrep -af "hoop_cem_host|pilot_then_cem_host|remote_noise_floor|mission_kiwanis_circle" | grep -v pgrep; then
  echo "CAMPAIGN_RUNNING; not deploying"; exit 1
fi
sed -i 's/\r$//' $D/*

cp $D/coral_behaviours.py $SRC/behaviours/
cp $D/skills.yaml $SRC/registry/
CHECK=1 TESTS='test_theta.py test_skill_registry.py' bash /tmp/remote_registry_test.sh 2>&1 \
  | grep -E ' ok|skills_sha256|Error|Traceback|FAIL' || true

docker exec "$CTR" bash -lc "mkdir -p $BK && cp -a /root/udrone_boat/behaviours/coral_behaviours.py /root/udrone_boat/registry/skills.yaml $BK/"
docker cp $D/coral_behaviours.py "$CTR:/root/udrone_boat/behaviours/coral_behaviours.py"
docker cp $D/skills.yaml "$CTR:/root/udrone_boat/registry/skills.yaml"
cp $D/coral_behaviours.py "$HOSTREPO/behaviours/"
cp $D/skills.yaml "$HOSTREPO/registry/"
cp $D/hoop_cem_host.sh "$HOSTREPO/experiments/"

docker exec "$CTR" bash -lc '
  set -e; cd /root/udrone_boat/behaviours
  python3 -m py_compile coral_behaviours.py
  python3 test_skill_registry.py
  python3 -c "import skill_registry as r; print(\"dock\", r.param(\"dock\",\"timeout_s\"), r.param(\"dock\",\"retry_s\"))"
  for p in $(pgrep -f "^python3 -u /root/udrone_boat/behaviours/coral_behaviours.py" || true); do kill "$p" || true; done
  sleep 3
  pgrep -f "^python3 -u /root/udrone_boat/behaviours/coral_behaviours.py" >/dev/null || \
    nohup /usr/local/bin/coral_behaviours.sh >>/root/log/coral_behaviours.log 2>&1 &
  sleep 8
  pgrep -af "^python3 -u /root/udrone_boat/behaviours/coral_behaviours.py"
  grep -a "skill registry" /root/log/coral_behaviours.log | tail -1
'
echo "DEPLOY_DONE backup=$BK"
