#!/usr/bin/env bash
# md5 of hoop/registry files: staged local copy vs container vs dreamslab checkout.
CTR=digital-twin-aquatic
D=/tmp/hoopsync
H=/home/jdas/digital-twins/udrone
sed -i 's/\r$//' $D/*
for f in run_hoop.py hoop_geom.py hoop_mpc.py skill_registry.py coral_behaviours.py test_hoop_corridor.py test_hoop_mpc.py skills.yaml; do
  case $f in skills.yaml) sub=registry ;; *) sub=behaviours ;; esac
  l=$(md5sum < $D/$f | cut -c1-8)
  c=$(docker exec $CTR md5sum /root/udrone_boat/$sub/$f 2>/dev/null | cut -c1-8)
  h=$(md5sum < $H/$sub/$f 2>/dev/null | cut -c1-8)
  echo "$f local=$l ctr=${c:-none} host=${h:-none}"
done
echo "== ctr run_hoop mtime"; docker exec $CTR ls -l --time-style=+%F_%T /root/udrone_boat/behaviours/run_hoop.py
echo "== host checkout git"; cd /home/jdas/digital-twins && git log -2 --format="%h %ad %s" --date=iso && git status --short udrone/behaviours/run_hoop.py udrone/behaviours/hoop_mpc.py udrone/behaviours/hoop_geom.py
pgrep -af "hoop_cem_host|mission_kiwanis" | grep -v pgrep || echo "idle"
exit 0
