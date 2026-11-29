#!/usr/bin/env bash
docker exec digital-twin-aquatic bash -lc '
  for f in $(grep -rlas HOOP_PARAMS /root/log/*.log /tmp/*.log /tmp/*.txt 2>/dev/null); do
    echo "== $f"; grep -a HOOP_PARAMS "$f" | tail -2 | cut -c1-400
  done
'
