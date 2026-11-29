#!/usr/bin/env bash
# Stratified starts: lap_frac (k + 0.5) / 8 * 0.25, k = 0..7, on the 20 m / 0.5 m/s circle.
MODE=paired STAMP=20261129 \
  CHAL=/root/log/coral_hoop_cem_g01_20261128/challenger_gen01.json \
  PHASES="1.96 5.89 9.82 13.74 17.67 21.60 25.53 29.45" \
  OUT=/root/log/coral_hoop_paired_g01_20261129 \
  LOG=/tmp/coral_hoop_paired_g01_20261129.log \
  bash /home/jdas/digital-twins/udrone/experiments/hoop_cem_host.sh
