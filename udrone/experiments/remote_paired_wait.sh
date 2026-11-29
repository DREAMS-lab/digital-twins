#!/usr/bin/env bash
# Usage: remote_paired_wait.sh <regex> <max_s>; then run the paired report.
LOG=/tmp/coral_hoop_paired_g01_20261129.log
OUT=/root/log/coral_hoop_paired_g01_20261129
end=$(( $(date +%s) + ${2:-3000} ))
until grep -qE "$1" $LOG || [ "$(date +%s)" -ge "$end" ]; do sleep 20; done
grep -E "FLY|SKIP|FAIL|WARN|HOOP_DONE" $LOG | tail -6
docker cp /tmp/remote_hoop_paired_report.py digital-twin-aquatic:/tmp/ >/dev/null
docker exec digital-twin-aquatic python3 /tmp/remote_hoop_paired_report.py $OUT
