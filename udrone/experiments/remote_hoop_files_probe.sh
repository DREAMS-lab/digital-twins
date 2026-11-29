#!/usr/bin/env bash
# Read-only: what the hoop episode logs contain.
docker exec digital-twin-aquatic bash -lc '
  E=/root/log/coral_hoop_cem_v2_20261129/candidate_00/ic_00
  R=$(ls -d $E/runs/*_hoop_* | head -1)
  echo "== run traj.csv"; head -3 $R/traj.csv; wc -l $R/traj.csv
  echo "== states.csv"; head -2 $E/states.csv; wc -l $E/states.csv
  echo "== verdict"; cat $E/hoop_verdict.json; echo
  echo "== run events"; cut -c1-260 $R/events.jsonl | tail -12
  echo "== run summary"; cut -c1-800 $R/summary.json
  echo "== hoop + hull collision geometry in the world"
  grep -n -i -A14 "hula\|hoop" /root/PX4-Autopilot/Tools/simulation/gz/worlds/kiwanis_lake.sdf | grep -i "model name\|pose\|radius\|length\|size\|mesh\|collision\|static" | head -30
  ls /root/PX4-Autopilot/Tools/simulation/gz/models | grep -i "udrone\|hoop\|hula"
'
exit 0
