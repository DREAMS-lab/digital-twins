#!/usr/bin/env bash
# Punch-fix smoke: incumbent theta on the four generation-0 starts.
# TAG names the attempt so each one keeps its own episodes and log.
TAG="${TAG:-a}"
MODE=smoke STAMP=20261129 \
  PHASES="${PHASES:-7.84 19.49 21.82 27.9}" \
  OUT=/root/log/coral_hoop_punchfix_smoke_${TAG}_20261129 \
  LOG=/tmp/coral_hoop_punchfix_smoke_${TAG}_20261129.log \
  bash /home/jdas/digital-twins/udrone/experiments/hoop_cem_host.sh
