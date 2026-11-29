#!/usr/bin/env bash
CTR=digital-twin-aquatic
D=/tmp/hoopsync
for f in run_hoop.py hoop_geom.py; do
  docker cp $CTR:/root/udrone_boat/behaviours/$f $D/ctr_$f
  echo "===== $f (container -> commit)"
  diff -u $D/ctr_$f $D/$f | head -150
done
exit 0
