#!/usr/bin/env bash
# Hoop CEM v2 generation 0: hoop transit from digital-twins 9ce7073 (gate hold,
# back-out, pass by progress through the disk). Seed 0 repeats the v1 gen-0
# candidates and starts, so the two generations compare directly.
OUT=/root/log/coral_hoop_cem_v2_20261129
docker exec digital-twin-aquatic bash -lc "mkdir -p $OUT && cat > $OUT/code_version.txt <<EOF
hoop code: digital-twins 9ce7073 Keep the hoop transit inside the opening.
run_hoop.py md5 $(docker exec digital-twin-aquatic bash -lc "tr -d '\r' < /root/udrone_boat/behaviours/run_hoop.py | md5sum | cut -c1-12")
v1 comparison: /root/log/coral_hoop_cem_20261128 (gen 0, same seed)
EOF"
MODE=gen GEN=0 SEED=0 STAMP=20261129 \
  OUT=$OUT \
  LOG=/tmp/coral_hoop_cem_v2_g00_20261129.log \
  bash /home/jdas/digital-twins/udrone/experiments/hoop_cem_host.sh
