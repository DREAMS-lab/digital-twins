#!/usr/bin/env bash
# Stage the punch fix in the scratch tree and run the offline tests in aquatic.
# Touches nothing the live sim reads.
set -euo pipefail
D=/tmp/punchfix
SRC=/tmp/regtest_src/udrone
sed -i 's/\r$//' $D/*
cp $D/hoop_geom.py $D/hoop_mpc.py $D/run_hoop.py $D/test_hoop_corridor.py $D/test_hoop_mpc.py \
   $D/test_skill_registry.py $SRC/behaviours/
cp $D/skills.yaml $SRC/registry/
cp $D/kiwanis_full.yaml $SRC/registry/missions/
cp $D/episode_rank.py $SRC/experiments/
CHECK=1 TESTS='test_theta.py test_skill_registry.py test_hoop_corridor.py test_hoop_mpc.py' \
  bash /tmp/remote_registry_test.sh 2>&1 | grep -vE '^\s*"(chase|glide|flare|capture|aft|kappa|hoop_cruise|gate_standoff|tag_thrust|turn_rate|approach_standoff|search_mps|view_stand|punch_mps|lost_s)' 
docker exec digital-twin-aquatic bash -lc 'cd /tmp/regtest/udrone/behaviours && python3 -m py_compile run_hoop.py hoop_geom.py && echo "run_hoop compiled"'
