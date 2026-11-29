#!/usr/bin/env bash
# Where does the hoop runner's stdout go, and what did the first fixed episode print?
docker exec digital-twin-aquatic bash -lc '
  ls -t $(grep -rlas "HOOP_PARAMS" /root/log/*.log /root/log/*/*.log /tmp/*.log /tmp/*.txt 2>/dev/null) | head -5
  f=$(ls -t $(grep -rlas "punch_vlat=" /root/log/*.log /root/log/*/*.log /tmp/*.log /tmp/*.txt 2>/dev/null) | head -1)
  echo "== $f"
  n=$(grep -an "punch_vlat=" "$f" | '"${PICK:-head -1}"' | cut -d: -f1)
  tail -n +$n "$f" | grep -aE "^HOOP_|Traceback|Error|^  File" | grep -avE "'"${DROP:-^HOOP_(HUD|MAP_TICK)}"'" | awk "{c[\$1]++; if (c[\$1] <= '"${PER:-6}"' || \$1 ~ /TOUCH|THROUGH|PUNCH|PASS|VERDICT|STOP|ABORT|LEAVE|GOAROUND/) print substr(\$0,1,230)}" | head -'"${MAXL:-150}"'
  echo "== counts"
  tail -n +$n "$f" | grep -aoE "^HOOP_[A-Z_]+" | sort | uniq -c | sort -rn | head -40
  cat /root/log/coral_hoop_punchfix_smoke_20261129/ic_00/hoop_verdict.json
'
