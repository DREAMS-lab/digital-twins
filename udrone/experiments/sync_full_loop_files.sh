#!/usr/bin/env bash
# Copy changed full-loop files from a staging dir into ~/digital-twins on dreamslab.
# Invoked after scp of a tarball into /tmp.
set -euo pipefail
STAGE="${1:-/tmp/coral_full_loop_stage}"
DST="${2:-$HOME/digital-twins}"
test -d "$STAGE"
mkdir -p "$DST/udrone/behaviours" "$DST/udrone/experiments"
cp -a "$STAGE/behaviours/." "$DST/udrone/behaviours/"
cp -a "$STAGE/experiments/." "$DST/udrone/experiments/"
echo "synced to $DST"
ls -la "$DST/udrone/behaviours/theta.py" "$DST/udrone/experiments/mission_kiwanis_circle.py"
