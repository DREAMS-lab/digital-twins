#!/usr/bin/env bash
docker exec digital-twin-aquatic bash -lc '
  cd /root/log
  grep -rl "dock detach timed out" --include="*.json*" coral_pilot_full_20261128 coral_noise_short_20261128 2>/dev/null | head -20
  echo ---
  grep -rh "dock detach timed out" --include="*.json*" coral_pilot_full_20261128 coral_noise_short_20261128 2>/dev/null | head -5 | cut -c1-600
  echo --- latch topic / plugin
  grep -n "DOCK_CMD\s*=\|LATCH\|latch_state\|class Latch" /root/udrone_boat/behaviours/coral_behaviours.py | head -20
'
