#!/bin/bash
# Install the lunar south pole pack into its twin container.
#   install.sh [ssh-host] [container]      defaults: dreamslab digital-twin-lunar-south-pole
#   install.sh --local [container]         docker on this machine
# The container is one made from the Locutus twin image with the simulator off
# (TWIN_SIM=false TWIN_QGC=false TWIN_TAGS=false TWIN_EXECUTOR=none TWIN_AGENT=true),
# as for moonfall. Environment LUNAR_MODEL_ARGS, LUNAR_TERRAIN_ARGS and
# LUNAR_KEEP_TERRAIN pass through to install_inner.sh.
set -euo pipefail
cd "$(dirname "$0")/.."
FILES=(lunar_south_pole moonfall/mk_models.py moonfall/plugin udrone/plugin
       badger/models/earth_rover badger/airframe)
ENVS="LUNAR_MODEL_ARGS='${LUNAR_MODEL_ARGS:-}' LUNAR_TERRAIN_ARGS='${LUNAR_TERRAIN_ARGS:-}' LUNAR_KEEP_TERRAIN='${LUNAR_KEEP_TERRAIN:-0}'"
INNER="rm -rf /root/digital-twins && mkdir -p /root/digital-twins && tar -xzf - -C /root/digital-twins && $ENVS bash /root/digital-twins/lunar_south_pole/install_inner.sh"
if [ "${1:-}" = "--local" ]; then
  C=${2:-digital-twin-lunar-south-pole}
  tar -czf - --exclude=__pycache__ "${FILES[@]}" | docker exec -i "$C" bash -c "$INNER"
else
  HOST=${1:-dreamslab}
  C=${2:-digital-twin-lunar-south-pole}
  tar -czf - --exclude=__pycache__ "${FILES[@]}" | ssh "$HOST" "docker exec -i $C bash -c \"$INNER\""
fi
