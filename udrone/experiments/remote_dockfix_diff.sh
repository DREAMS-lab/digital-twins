#!/usr/bin/env bash
CTR=digital-twin-aquatic
D=/tmp/dockfix
sed -i 's/\r$//' $D/*
docker cp $CTR:/root/udrone_boat/behaviours/coral_behaviours.py $D/ctr_coral_behaviours.py
docker cp $CTR:/root/udrone_boat/registry/skills.yaml $D/ctr_skills.yaml
echo "== coral_behaviours.py (container -> local)"
diff $D/ctr_coral_behaviours.py $D/coral_behaviours.py
echo "== skills.yaml (container -> local)"
diff $D/ctr_skills.yaml $D/skills.yaml
echo "== host checkout vs container"
diff -q /home/jdas/digital-twins/udrone/behaviours/coral_behaviours.py $D/ctr_coral_behaviours.py
diff -q /home/jdas/digital-twins/udrone/registry/skills.yaml $D/ctr_skills.yaml
diff -q /home/jdas/digital-twins/udrone/experiments/hoop_cem_host.sh $D/hoop_cem_host.sh
exit 0
