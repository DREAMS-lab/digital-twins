#!/usr/bin/env bash
LOG=/tmp/coral_hoop_paired_g01_20261129.log
OUT=/root/log/coral_hoop_paired_g01_20261129
for i in $(seq 1 60); do
  hit=$(docker exec digital-twin-aquatic bash -lc "cat $OUT/*/ic_*/events.jsonl 2>/dev/null | grep -E '\"-?dock|dock_done|dock detach' | grep -E 'dock_done|failed' | head -3")
  if [ -n "$hit" ]; then echo "$hit"; break; fi
  sleep 15
done
grep -E "RESTART_OK|READY|FLY|SKIP|FAIL|WARN" $LOG | tail -8
