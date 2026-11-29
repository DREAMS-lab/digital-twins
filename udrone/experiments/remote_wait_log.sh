#!/usr/bin/env bash
# Usage: remote_wait_log.sh <log> <regex> <max_s> ; prints matching progress lines.
log=$1; pat=$2; max=${3:-900}
end=$(( $(date +%s) + max ))
while [ "$(date +%s)" -lt "$end" ]; do
  if grep -Eq "$pat" "$log" 2>/dev/null; then break; fi
  sleep 15
done
grep -E "HOOP_|RESTART|READY|FLY|STEP|IC_PHASE|EPISODE_DONE|SKIP|FAIL|EXIT|Traceback|Error" "$log" | tail -40
