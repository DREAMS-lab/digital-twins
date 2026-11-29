#!/usr/bin/env bash
# Usage: remote_punchlines_watch.sh <dir> <host log>
# The hoop runner's stdout (/tmp/coral_hoop.log in aquatic) is overwritten by
# every episode. Keep the punch lines of each one: snapshot every 15 s into
# <dir>/<seq>_<key>.txt, where key is a hash of the log's first lines.
# Stops when the host log's current run prints HOOP_DONE.
DIR=$1; LOG=$2
mkdir -p "$DIR"
seq=0; last=""
while true; do
  snap=$(docker exec digital-twin-aquatic bash -lc \
    "head -6 /tmp/coral_hoop.log | md5sum | cut -c1-8; grep -aE '^HOOP_(PARAMS|CORRIDOR|PUNCH|TOUCH|PLANE|BEHAVIOUR|GOAROUND|REACQUIRE)' /tmp/coral_hoop.log | cut -c1-230" 2>/dev/null)
  key=$(printf '%s\n' "$snap" | head -1)
  if [ -n "$key" ]; then
    if [ "$key" != "$last" ]; then seq=$((seq + 1)); last=$key; fi
    printf '%s\n' "$snap" | tail -n +2 >"$DIR/$(printf '%02d' $seq)_$key.txt"
  fi
  if awk '/^HOOP_START/{d=0} /^HOOP_DONE/{d=1} END{exit !d}' "$LOG" 2>/dev/null; then break; fi
  sleep 15
done
