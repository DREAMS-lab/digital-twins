#!/usr/bin/env bash
# Usage: remote_punchfix_replay.sh <label> <container root>
# Contact replay (collision shapes against the logged poses) and per-punch table.
for f in remote_hoop_contact.py remote_hoop_punch.py; do
  sed -i 's/\r$//' /tmp/$f; docker cp /tmp/$f digital-twin-aquatic:/tmp/$f >/dev/null
done
docker exec digital-twin-aquatic nice -n 15 python3 /tmp/remote_hoop_contact.py "$1=$2"
echo "===== punches ====="
docker exec digital-twin-aquatic nice -n 15 python3 /tmp/remote_hoop_punch.py "$2" "$1"
