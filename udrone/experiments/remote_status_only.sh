#!/usr/bin/env bash
set -euo pipefail
uptime
docker exec digital-twin-aquatic simctl status | head -30
docker exec digital-twin-aquatic bash -lc 'pgrep -af /usr/local/bin/simctl || echo no_simctl; ls /root/.sim_hold 2>&1 || true'
