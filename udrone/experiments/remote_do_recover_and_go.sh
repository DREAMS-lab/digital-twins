#!/usr/bin/env bash
set -euo pipefail
sed -i 's/\r$//' /tmp/remote_hard_recover.sh /tmp/remote_launch_go_noviews.sh /tmp/pilot_then_cem_host.sh
echo "==== HARD RECOVER ===="
bash /tmp/remote_hard_recover.sh
echo "==== LAUNCH NO-VIEWS CAMPAIGN ===="
bash /tmp/remote_launch_go_noviews.sh
echo "==== DONE LAUNCH $(date -Is) ===="
