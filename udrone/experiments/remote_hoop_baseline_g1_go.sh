#!/usr/bin/env bash
H=/home/jdas/digital-twins/udrone/experiments/hoop_cem_host.sh
MODE=smoke PHASES="7.84 19.49 21.82 27.9" \
  OUT=/root/log/coral_hoop_baseline_g00_20261128 \
  LOG=/tmp/coral_hoop_baseline_g00_20261128.log \
  bash "$H"
MODE=gen GEN=1 SEED=1 \
  FROM_GEN=/root/log/coral_hoop_cem_20261128/generation_00.json \
  OUT=/root/log/coral_hoop_cem_g01_20261128 \
  LOG=/tmp/coral_hoop_cem_g01_20261128.log \
  bash "$H"
