#!/usr/bin/env bash
# Read-only: find the ring's collision geometry.
docker exec -e GZ_PARTITION=aquatic digital-twin-aquatic bash -lc '
  W=/root/PX4-Autopilot/Tools/simulation/gz/worlds/kiwanis_lake.sdf
  echo "== world lines 1-12"; sed -n "1,12p" $W | cut -c1-200
  echo "== includes / models in world"; grep -n "<include>\|<uri>\|<model name" $W | head -30
  echo "== files mentioning hoop geometry"
  grep -rli "hoop\|hula" /root/PX4-Autopilot/Tools/simulation/gz/models/*/model.sdf /root/PX4-Autopilot/Tools/simulation/gz/worlds/*.sdf /root/udrone_boat/models /root/udrone_boat/worlds 2>/dev/null | head
  for f in $(grep -rli "hoop\|hula" /root/PX4-Autopilot/Tools/simulation/gz/models/*/model.sdf /root/udrone_boat/models 2>/dev/null | grep "\.sdf$" | head -3); do
    echo "== $f"; grep -c "<collision" $f
    grep -n "<model name\|<static\|<link name" $f | head -8
    awk "/<collision/,/<\/collision>/" $f | tr -s " " | head -24
    echo "-- pose spread of collisions"
    grep -o "<collision name=\"[^\"]*\"><pose>[^<]*</pose>" $f | head -6
    grep -o "<collision name=\"[^\"]*\"><pose>[^<]*</pose>" $f | tail -3
  done
  echo "== live models"; timeout 5 gz model --list 2>/dev/null | head -20
'
exit 0
