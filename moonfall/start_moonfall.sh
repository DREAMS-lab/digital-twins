#!/bin/bash
# Start the moonfall-dreams lunar-orbit twin: the station (PX4 instance 0, which
# also starts Gazebo) and the chaser (instance 1) 10 m behind it on the V-bar at the
# hold depth (MOONFALL_CHASER_POSE=0,0,-1.5 puts it on the docking axis instead).
#   start_moonfall.sh [--gui]
# Logs: /root/log/moonfall_{station,dreams}.log
set -euo pipefail
export ROS_DOMAIN_ID=63
export GZ_PARTITION=moonfall
export GZ_SIM_SYSTEM_PLUGIN_PATH=/usr/local/lib/moonfall${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}
WORLD=lunar_orbit
CHASER_POSE=${MOONFALL_CHASER_POSE:--10,0,-1.5}
[ "${1:-}" = "--gui" ] || export HEADLESS=1
# Camera sensors need a GL context: VirtualGL onto the host GPU, windows on the
# container's VNC desktop (as start_twin.sh does for Locutus).
export DISPLAY=:1
export PATH=$PATH:/opt/VirtualGL/bin
VGL=$(command -v vglrun || true)

if pgrep -x px4 >/dev/null || pgrep -f '^gz sim' >/dev/null; then
  echo "a simulator is already running; stop it first: stop_moonfall.sh" >&2
  exit 1
fi
mkdir -p /root/log
ROOT=/root/PX4-Autopilot/build/px4_sitl_default

(
  cd "$ROOT"
  setsid nohup env PX4_SYS_AUTOSTART=4090 PX4_SIM_MODEL=moonfall_station \
    PX4_GZ_WORLD=$WORLD PX4_GZ_MODEL_POSE=0,0,0 PX4_UXRCE_DDS_NS=station \
    $VGL ./bin/px4 -d > /root/log/moonfall_station.log 2>&1 < /dev/null &
)

for _ in $(seq 1 120); do
  gz topic -l 2>/dev/null | grep -q "^/world/$WORLD/clock$" && break
  sleep 1
done
for _ in $(seq 1 60); do
  gz model --list 2>/dev/null | grep -q moonfall_station_0 && break
  sleep 1
done

# The station marker's odometry, for ROS (rqt, rviz) in the world frame.
(
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  setsid nohup ros2 run ros_gz_bridge parameter_bridge \
    '/moonfall/station_marker/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry' \
    > /root/log/moonfall_bridge.log 2>&1 < /dev/null &
)

(
  cd "$ROOT/rootfs"
  setsid nohup env PX4_SYS_AUTOSTART=4090 PX4_SIM_MODEL=moonfall_dreams \
    PX4_GZ_WORLD=$WORLD PX4_GZ_MODEL_POSE="$CHASER_POSE" PX4_UXRCE_DDS_NS=dreams \
    $VGL ../bin/px4 -i 1 -d > /root/log/moonfall_dreams.log 2>&1 < /dev/null &
)
if [ -z "${HEADLESS:-}" ]; then
  # Watch from beside and below the station, looking up the docking axis.
  for _ in $(seq 1 60); do
    gz service -l 2>/dev/null | grep -q '^/gui/follow$' && break
    sleep 1
  done
  sleep 3
  gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 3000 \
    --req 'data: "moonfall_station_0"' > /dev/null
  gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean --timeout 3000 \
    --req 'x: -2.2, y: -2.2, z: -0.6' > /dev/null
fi
command -v moonfall_supervisor.sh > /dev/null && moonfall_supervisor.sh
echo "moonfall started: station_0 at origin, dreams_1 at $CHASER_POSE (domain 63, partition moonfall)"
