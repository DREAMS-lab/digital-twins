#!/usr/bin/env bash
set -euo pipefail
F=/tmp/regtest_src/udrone/registry/missions/kiwanis_full.yaml
sed -i 's/\r$//' "$F"
cp "$F" /home/jdas/digital-twins/udrone/registry/missions/
docker cp "$F" digital-twin-aquatic:/root/udrone_boat/registry/missions/
docker exec digital-twin-aquatic bash -lc '
  cd /root/udrone_boat/behaviours
  python3 test_skill_registry.py
  python3 skill_registry.py check | grep -E "mission_sha|incumbent_version"
'
