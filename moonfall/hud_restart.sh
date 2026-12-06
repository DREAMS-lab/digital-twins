#!/bin/bash
# (Re)start the persistent HUD publisher (moonfall_dock.py --hud-only, /dreams/hud/debug_image).
# A script, not an inline bash -c: pkill -f would match the inline command line and kill itself.
export GZ_PARTITION=moonfall ROS_DOMAIN_ID=63
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source /root/ros2_ws/install/setup.bash
pkill -f '[m]oonfall_dock.py --hud-only'
sleep 2
pkill -9 -f '[m]oonfall_dock.py --hud-only'
cd /root/moonfall/behaviours || exit 1
setsid nohup python3 moonfall_dock.py --hud-only > /root/log/hud_only.log 2>&1 < /dev/null &
