#!/bin/bash
# Install moonfall-dreams into its twin container from a local checkout.
#   moonfall/install.sh [ssh-host] [container]
set -euo pipefail
HOST=${1:-dreamslab}
CTR=${2:-digital-twin-moonfall}
cd "$(dirname "$0")/.."
tar czf - moonfall/mk_models.py moonfall/model moonfall/plugin moonfall/world moonfall/behaviours moonfall/registry moonfall/*.sh \
    udrone/plugin/LinkAttacher.cc udrone/plugin/LinkAttacher.hh udrone/model/heron |
  ssh -o BatchMode=yes "$HOST" "docker exec -i $CTR bash -c 'rm -rf /root/digital-twins && mkdir -p /root/digital-twins && tar xzf - -C /root/digital-twins && bash /root/digital-twins/moonfall/install_inner.sh'"
