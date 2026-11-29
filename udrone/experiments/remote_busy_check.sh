#!/usr/bin/env bash
echo "== host campaign processes"
pgrep -af "pilot_then_cem|noise_floor|cem_|mission_kiwanis|remote_" | grep -v pgrep | grep -v busy_check
echo "== host lock"
ls -la /tmp/coral_pilot_cem.lock 2>&1
echo "== container experiment processes"
docker exec digital-twin-aquatic bash -lc 'pgrep -af "mission_kiwanis|cem_|promote_paired|run_hoop|run_rendezvous|run_approach" | grep -v pgrep'
echo "== newest logs"
docker exec digital-twin-aquatic bash -lc 'ls -dt --time-style=+%F_%T /root/log/coral_* 2>/dev/null | head -5 | xargs -r ls -ld --time-style=+%F_%T'
echo "== container dock params"
docker exec digital-twin-aquatic bash -lc 'grep -n "timeout_s\|retry_s" /root/udrone_boat/registry/skills.yaml | head; grep -c "next_send" /root/udrone_boat/behaviours/coral_behaviours.py'
date
exit 0
