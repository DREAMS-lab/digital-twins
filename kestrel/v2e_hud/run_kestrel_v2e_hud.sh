#!/bin/bash
# Run the Kestrel v2e event-camera HUD inside digital-twin-locutus.
# v2e 1.7.0 (last release supporting Python 3.10), torch CPU and numpy<2 live
# in /root/v2e-libs so the container's system Python is untouched. The system
# LD_LIBRARY_PATH carries an old libtorch 1.8, so the private torch lib goes first.
#
#   bash /root/kestrel-tools/run_kestrel_v2e_hud.sh                 # publish /kestrel/hud/event_debug_image
#   bash /root/kestrel-tools/run_kestrel_v2e_hud.sh --sample /tmp/kestrel_v2e_hud.png
set -e
set +u
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash
# Same ROS domain as the rest of the container (see /root/.bashrc).
_hhash="$(printf '%s' "$(hostname)" | md5sum | cut -c1-8)"
export ROS_DOMAIN_ID=$(( 16#$_hhash % 102 ))
export PYTHONPATH=/root/v2e-libs:$PYTHONPATH
export LD_LIBRARY_PATH=/root/v2e-libs/torch/lib:$LD_LIBRARY_PATH
cd /root/kestrel-tools
exec python3 -u /root/kestrel-tools/kestrel_v2e_hud.py "$@"
