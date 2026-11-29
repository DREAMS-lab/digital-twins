#!/usr/bin/env bash
set -euo pipefail
docker exec -e UDRONE_BEHAVIOURS=/root/udrone_boat/behaviours digital-twin-aquatic bash -lc '
  rm -rf /tmp/hoop_prepare_dry
  cd /root/udrone_boat/experiments
  python3 cem_prepare_gen.py --out /tmp/hoop_prepare_dry --seed 0 --generation 0 --block hoop | tail -3
  cat /tmp/hoop_prepare_dry/ics_gen00.txt
  python3 - <<EOF
import json
p = json.load(open("/tmp/hoop_prepare_dry/plan_gen00.json"))
print("keys", p["keys"])
print("variant", p["variant"], "ic", p["ic"], "n", p["n"])
print("mu", p["mu"])
EOF
  cmp -s /root/udrone_boat/behaviours/theta.json <(cd /root/udrone_boat/behaviours && python3 -c "import skill_registry as r, theta as th, json; print(json.dumps(th.clamp(r.load_incumbent()[\"theta\"]), indent=2, sort_keys=True))") && echo "live theta.json = incumbent v1"
'
