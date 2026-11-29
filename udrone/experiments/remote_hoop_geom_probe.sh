#!/usr/bin/env bash
# Read-only: collision geometry of the ring and the xudrone hull.
docker exec digital-twin-aquatic bash -lc '
  W=/root/PX4-Autopilot/Tools/simulation/gz/worlds/kiwanis_lake.sdf
  M=/root/PX4-Autopilot/Tools/simulation/gz/models
  echo "== world: hoop include / model"
  grep -n -i "hoop\|hula\|torus\|ring" $W | head -20
  echo "== hoop model dirs"; ls $M | grep -i "hoop\|hula\|ring"; ls /root/udrone_boat 2>/dev/null
  for d in $(ls -d $M/*hoop* $M/*hula* 2>/dev/null); do
    echo "== $d"; ls $d; grep -n -i "collision\|<pose\|radius\|length\|<size\|<uri\|<scale\|static" $d/model.sdf | head -60
  done
  echo "== xudrone collisions"
  awk "/<collision/,/<\/collision>/" $M/xudrone/model.sdf | grep -v "^\s*$" | head -120
  echo "== xudrone link poses"
  grep -n "<link name\|<pose" $M/xudrone/model.sdf | head -40
'
exit 0
