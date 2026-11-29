#!/usr/bin/env bash
# Deploy the hoop punch fix (settled entry, pursuit steering, hull-aware abort,
# ring contact in the verdict and ranking) to aquatic and the dreamslab
# checkout. Refuses while a campaign runs. Restarts coral_behaviours only.
set -euo pipefail
CTR=digital-twin-aquatic
D=/tmp/punchfix
HOSTREPO=/home/jdas/digital-twins/udrone
BK=/root/log/punchfix_backup_$(date +%Y%m%d_%H%M%S)

if pgrep -af "hoop_cem_host|pilot_then_cem_host|remote_noise_floor|mission_kiwanis_circle" | grep -v pgrep; then
  echo "CAMPAIGN_RUNNING; not deploying"; exit 1
fi
sed -i 's/\r$//' $D/*

BEH="hoop_geom.py run_hoop.py test_hoop_corridor.py test_hoop_mpc.py test_skill_registry.py"
docker exec "$CTR" bash -lc "
  mkdir -p $BK && cd /root/udrone_boat &&
  cp -a behaviours/hoop_geom.py behaviours/run_hoop.py behaviours/test_hoop_corridor.py \
        behaviours/test_skill_registry.py registry/skills.yaml registry/missions/kiwanis_full.yaml \
        experiments/episode_rank.py $BK/"
for f in $BEH; do
  docker cp $D/$f "$CTR:/root/udrone_boat/behaviours/$f"
  cp $D/$f "$HOSTREPO/behaviours/$f"
done
docker cp $D/skills.yaml "$CTR:/root/udrone_boat/registry/skills.yaml"
docker cp $D/kiwanis_full.yaml "$CTR:/root/udrone_boat/registry/missions/kiwanis_full.yaml"
docker cp $D/episode_rank.py "$CTR:/root/udrone_boat/experiments/episode_rank.py"
cp $D/skills.yaml "$HOSTREPO/registry/skills.yaml"
cp $D/kiwanis_full.yaml "$HOSTREPO/registry/missions/kiwanis_full.yaml"
cp $D/episode_rank.py "$HOSTREPO/experiments/episode_rank.py"

docker exec "$CTR" bash -lc '
  set -e; cd /root/udrone_boat/behaviours
  python3 -m py_compile run_hoop.py hoop_geom.py ../experiments/episode_rank.py
  for t in test_theta.py test_skill_registry.py test_hoop_corridor.py test_hoop_mpc.py; do python3 $t; done
  python3 skill_registry.py install >/dev/null
  python3 skill_registry.py check | grep -E "skills_sha|theta_space|incumbent_version|mission_sha"
  for p in $(pgrep -f "^python3 -u /root/udrone_boat/behaviours/coral_behaviours.py" || true); do kill "$p" || true; done
  sleep 3
  pgrep -f "^python3 -u /root/udrone_boat/behaviours/coral_behaviours.py" >/dev/null || \
    nohup /usr/local/bin/coral_behaviours.sh >>/root/log/coral_behaviours.log 2>&1 &
  sleep 8
  pgrep -af "^python3 -u /root/udrone_boat/behaviours/coral_behaviours.py"
'
echo "DEPLOY_DONE backup=$BK"
