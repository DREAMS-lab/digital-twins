#!/usr/bin/env bash
LOG=/tmp/coral_hoop_cem_v2_g00_20261129.log
OUT=/root/log/coral_hoop_cem_v2_20261129
end=$(( $(date +%s) + ${1:-1500} ))
until grep -qE "RESTART g00-c00-ic1|SKIP|Traceback" $LOG || [ "$(date +%s)" -ge "$end" ]; do sleep 15; done
grep -E "FLY|SKIP|FAIL|WARN|STEP|Traceback" $LOG | tail -8
docker cp /tmp/remote_hoop_smoke_report.py digital-twin-aquatic:/tmp/ 2>/dev/null
docker exec digital-twin-aquatic python3 /tmp/remote_hoop_smoke_report.py $OUT/candidate_00 2>&1 | cut -c1-300
