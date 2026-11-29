#!/usr/bin/env bash
set -euo pipefail
CTR=digital-twin-aquatic

docker exec "$CTR" bash -lc '
grep -n coral_behaviours /usr/local/bin/start_twin.sh /usr/local/bin/*.sh /root/*.sh 2>/dev/null | head -40
echo ---
# find a working wrapper
ls /usr/local/bin/*coral* 2>/dev/null
ls /root/udrone_boat/behaviours/*.sh 2>/dev/null
'

# Extract the coral start snippet from start_twin if present
docker exec "$CTR" bash -lc '
python3 - <<PY
from pathlib import Path
for p in Path("/usr/local/bin").glob("*.sh"):
    t = p.read_text(errors="ignore")
    if "coral_behaviours" in t:
        print("FILE", p)
        for i, line in enumerate(t.splitlines(), 1):
            if "coral" in line.lower():
                print(f"{i}: {line}")
PY
'
