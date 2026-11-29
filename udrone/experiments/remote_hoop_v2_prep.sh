#!/usr/bin/env bash
# Sync the hoop tests from the 9ce7073 commit, run every behaviour test in
# the container, and confirm the registry state before hoop CEM v2.
set -euo pipefail
CTR=digital-twin-aquatic
D=/tmp/hoopsync
H=/home/jdas/digital-twins/udrone
if pgrep -af "hoop_cem_host|mission_kiwanis_circle" | grep -v pgrep; then echo "BUSY"; exit 1; fi
for f in test_hoop_corridor.py test_hoop_mpc.py; do
  docker cp $D/$f $CTR:/root/udrone_boat/behaviours/$f
  cp $D/$f $H/behaviours/$f
done
docker exec $CTR bash -lc '
  set -e; cd /root/udrone_boat/behaviours
  python3 -m py_compile run_hoop.py hoop_geom.py hoop_mpc.py
  for t in test_hoop_corridor.py test_hoop_mpc.py test_skill_registry.py test_theta.py; do
    python3 $t >/tmp/$t.out 2>&1 && echo "$t ok" || { echo "$t FAIL"; tail -15 /tmp/$t.out; }
  done
  python3 skill_registry.py install >/dev/null
  python3 skill_registry.py check | grep -E "theta_space|incumbent_version|incumbent_theta|mission_sha|skills_sha"
'
