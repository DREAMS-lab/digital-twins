#!/usr/bin/env bash
# Stop the hoop host runner (smoke / gen / paired) and the episode in aquatic.
# Leaves the sim up and the live theta.json at the registry incumbent.
for pat in remote_punchfix_smoke_go remote_punchfix_gen_go hoop_cem_host; do
  for p in $(pgrep -f "$pat" || true); do
    [ "$p" = "$$" ] && continue
    echo "kill $p $(ps -o args= -p $p | cut -c1-100)"; kill "$p" 2>/dev/null || true
  done
done
sleep 2
for p in $(pgrep -f "hoop_cem_host" || true); do kill -9 "$p" 2>/dev/null || true; done
for p in $(pgrep -f "docker exec.*(mission_kiwanis_circle|simctl restart)" || true); do kill "$p" 2>/dev/null || true; done
sed -i 's/\r$//' /tmp/remote_stop_cem2.sh
bash /tmp/remote_stop_cem2.sh
