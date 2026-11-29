#!/usr/bin/env bash
# Usage: remote_wait_run.sh <log> <regex> <max_s>
# Like remote_wait_log.sh, but only looks at lines after the last HOOP_START,
# so an appended log from an earlier run cannot satisfy the wait.
log=$1; pat=$2; max=${3:-900}
end=$(( $(date +%s) + max ))
cur() { awk '/^HOOP_START/{buf=""} {buf=buf $0 "\n"} END{printf "%s", buf}' "$log" 2>/dev/null; }
while [ "$(date +%s)" -lt "$end" ]; do
  if cur | grep -Eq "$pat"; then break; fi
  sleep 15
done
cur | grep -E "HOOP_|RESTART_FAIL|FLY|STEP|EPISODE_DONE|SKIP|FAIL|Traceback|Error" | tail -${TAILN:-30}
date
