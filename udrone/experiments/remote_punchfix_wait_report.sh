#!/usr/bin/env bash
# Usage: remote_punchfix_wait_report.sh <host log> <container out dir> <depth> [max_s] [punchlines dir]
# Wait for HOOP_DONE in the current run, then print verdicts and punch lines.
LOG=$1; OUT=$2; DEPTH=${3:-1}; MAX=${4:-1500}; PL=${5:-}
bash /tmp/remote_wait_run.sh "$LOG" 'HOOP_DONE' "$MAX" | grep -E 'STEP hoop|EPISODE_DONE|HOOP_DONE|SKIP|FAIL|Sun|Mon'
docker cp /tmp/remote_punchfix_report.py digital-twin-aquatic:/tmp/ >/dev/null
docker exec digital-twin-aquatic env VERBOSE=0 python3 /tmp/remote_punchfix_report.py "$OUT" "$DEPTH"
if [ -n "$PL" ]; then
  sleep 16
  for f in "$PL"/*.txt; do
    echo "== $(basename "$f")"
    grep -avE '^HOOP_(PARAMS|CORRIDOR)' "$f" | cut -c1-200
  done
fi
