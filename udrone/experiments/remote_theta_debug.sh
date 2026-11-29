#!/usr/bin/env bash
docker exec digital-twin-aquatic bash -lc '
  ls -la /root/udrone_boat/experiments/theta.py /root/udrone_boat/experiments/skill_registry.py 2>&1
  cat /root/udrone_boat/behaviours/theta.json
  echo "UDRONE_THETA_FILE=${UDRONE_THETA_FILE:-unset}"
  cd /root/udrone_boat/experiments
  python3 - <<EOF
import sys, json
sys.path.insert(0, ".")
import mission_kiwanis_circle as m
import theta as th, skill_registry as r
print("theta module", th.__file__)
print("THETA_PATH", m.THETA_PATH)
live = th.load(m.THETA_PATH)
inc = th.clamp(r.load_incumbent()["theta"])
print("live", json.dumps(live, sort_keys=True))
print("inc ", json.dumps(inc, sort_keys=True))
print({k: (live[k], inc[k]) for k in live if live[k] != inc[k]})
print(th.sha256(live), th.sha256(inc))
EOF
'
