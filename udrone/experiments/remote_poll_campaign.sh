#!/usr/bin/env bash
set -euo pipefail
echo "==== campaign markers ===="
grep -E 'RESTART_OK|FLY_|EPISODE_DONE|STEP |CAMPAIGN|CEM_|ERROR|FAIL|RESTART ' \
  /tmp/coral_pilot_cem_campaign.log | tail -50 || true
echo "==== pid ===="
alive=0
for pf in /tmp/coral_pilot_cem.pid /tmp/coral_resume.pid; do
  pid=$(cat "$pf" 2>/dev/null || true)
  if [[ -n "${pid:-}" ]] && ps -p "$pid" >/dev/null 2>&1; then
    echo "$pf"
    ps -p "$pid" -o pid,etime,cmd
    alive=1
  fi
done
# Parent may be the resume script; also match by name.
pgrep -af 'remote_resume_pilot_cem|pilot_then_cem_host' | grep -v pgrep | head -5 || true
[[ $alive -eq 1 ]] || echo "(no campaign pid file live; check mission procs below)"
echo "==== status ===="
docker exec digital-twin-aquatic simctl status 2>&1 | tail -14
echo "==== episode rows ===="
docker exec digital-twin-aquatic bash -lc '
  for d in /root/udrone_boat/out/pilot_full_mission/episode_*/states.csv; do
    [ -f "$d" ] || continue
    echo "$(dirname "$d" | xargs basename) $(wc -l < "$d") lines"
  done
' 2>/dev/null || true
echo "==== mission procs ===="
pgrep -af 'mission_kiwanis|run_hoop|run_rendezvous|run_approach' | grep -v pgrep | head -10 || true
