#!/bin/bash
# Start the lunar south pole twin: Gazebo with the connecting-ridge world, the
# rover (PX4 instance 0, /rover) and the moonfall hopper latched on its landing
# pad (PX4 instance 1, /dreams), then the ROS side (sensor bridges, site TF).
#   start_lunar.sh [--headless]
# With the GUI: the Gazebo client on the left of the VNC desktop and, unless
# LUNAR_HUD=0, the AR HUD (ros/lunar_hud.py: both vehicles' cameras with the
# mission overlaid, site map, nav and plan state) in rqt_image_view on the right.
# Navigation per vehicle (default truth: Gazebo odometry into EKF2):
#   LUNAR_NAV_ROVER=slam   EKF2 on the lidar SLAM pose (compute sidecar, compute/run_compute.sh)
#   LUNAR_NAV_HOPPER=vo    EKF2 on down-camera visual odometry + laser altimeter (ros/hopper_vo.py)
# In those modes Gazebo's odometry is moved to /lunar/truth/<model>/odometry, for scoring only.
# Logs: /root/log/lunar_{gz,gui,rover,dreams,bridge,site_tf,hopper_ctl,rover_ctl,slam_ev,hopper_vo,hud,rqt}.log
set -euo pipefail
export ROS_DOMAIN_ID=${LUNAR_ROS_DOMAIN_ID:-32}
export GZ_PARTITION=lunar_south_pole
WORLD=lunar_south_pole
HOME_DIR=/root/lunar_south_pole
PX4=/root/PX4-Autopilot
ROOT=$PX4/build/px4_sitl_default
ROVER=lunar_rover_0
HOPPER=moonfall_hopper_1
GUI=1
NAV_ROVER=${LUNAR_NAV_ROVER:-truth}
NAV_HOPPER=${LUNAR_NAV_HOPPER:-truth}
[ "${1:-}" = "--headless" ] && GUI=0

if pgrep -x px4 >/dev/null || pgrep -f '^gz sim' >/dev/null; then
  echo "a simulator is already running; stop it first: stop_lunar.sh" >&2
  exit 1
fi
mkdir -p /root/log

# Camera and lidar sensors need a GL context: VirtualGL onto the host GPU,
# windows on the container's VNC desktop (as start_twin.sh does for Locutus).
export DISPLAY=:1
export PATH=$PATH:/opt/VirtualGL/bin
VGL=$(command -v vglrun || true)

export GZ_SIM_RESOURCE_PATH=${GZ_SIM_RESOURCE_PATH:-}
export GZ_SIM_SYSTEM_PLUGIN_PATH=/usr/local/lib/lunar_south_pole${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}
# shellcheck disable=SC1091
. "$ROOT/rootfs/gz_env.sh"

# Spawn poses from the terrain: the rover on the ground at the site's spawn
# point, the hopper in the pad nest (the latch seats and welds it).
read -r RX RY RZ RYAW HX HY HZ <<<"$(python3 - <<'PY'
import json, math
s = json.load(open("/root/lunar_south_pole/terrain/site.json"))
p, n = s["spawn"], s["pad_nest"]["xyz"]
c, sn = math.cos(p["yaw"]), math.sin(p["yaw"])
rz = p["z"] + 0.05
print(p["x"], p["y"], rz, p["yaw"],
      p["x"] + c * n[0] - sn * n[1], p["y"] + sn * n[0] + c * n[1], rz + n[2] + 0.03)
PY
)"
quat() { python3 -c "import math,sys; y=float(sys.argv[1]); print(f'x: 0, y: 0, z: {math.sin(y/2)}, w: {math.cos(y/2)}')" "$1"; }

setsid nohup $VGL gz sim --verbose=1 -r -s "$PX4/Tools/simulation/gz/worlds/$WORLD.sdf" \
  > /root/log/lunar_gz.log 2>&1 < /dev/null &
for _ in $(seq 1 180); do
  gz topic -l 2>/dev/null | grep -q "^/world/$WORLD/clock$" && break
  sleep 1
done
gz topic -l 2>/dev/null | grep -q "^/world/$WORLD/clock$" || { echo "Gazebo did not start; see /root/log/lunar_gz.log" >&2; exit 1; }

model_file() {   # model directory, instance name, nav mode -> the SDF to spawn
  local src="$PX4_GZ_MODELS/$1/model.sdf"
  if [ "$3" = truth ]; then echo "$src"; return; fi
  local dst="$PX4_GZ_MODELS/$1/model_vision.sdf"
  sed "s|<dimensions>3</dimensions>|<dimensions>3</dimensions><odom_topic>/lunar/truth/$2/odometry</odom_topic><odom_covariance_topic>/lunar/truth/$2/odometry_with_covariance</odom_covariance_topic>|" \
    "$src" > "$dst"
  echo "$dst"
}
spawn() {   # model directory, instance name, nav mode, x y z yaw
  gz service -s "/world/$WORLD/create" --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 20000 \
    --req "sdf_filename: \"$(model_file "$1" "$2" "$3")\", name: \"$2\", allow_renaming: false, pose: { position: { x: $4, y: $5, z: $6 }, orientation: { $(quat "$7") } }" > /dev/null
}
spawn lunar_rover "$ROVER" "$NAV_ROVER" "$RX" "$RY" "$RZ" "$RYAW"
sleep 3
spawn moonfall_hopper "$HOPPER" "$NAV_HOPPER" "$HX" "$HY" "$HZ" "$RYAW"
px4_nav() { [ "$1" = truth ] && echo truth || echo vision; }

(
  cd "$ROOT"
  setsid nohup env PX4_SYS_AUTOSTART=4025 PX4_SIM_MODEL=lunar_rover PX4_GZ_STANDALONE=1 LUNAR_NAV="$(px4_nav "$NAV_ROVER")" \
    PX4_GZ_WORLD=$WORLD PX4_GZ_MODEL_NAME=$ROVER PX4_UXRCE_DDS_NS=rover \
    ./bin/px4 -d > /root/log/lunar_rover.log 2>&1 < /dev/null &
)
sleep 4
(
  cd "$ROOT/rootfs"
  setsid nohup env PX4_SYS_AUTOSTART=4091 PX4_SIM_MODEL=moonfall_hopper PX4_GZ_STANDALONE=1 LUNAR_NAV="$(px4_nav "$NAV_HOPPER")" \
    PX4_GZ_WORLD=$WORLD PX4_GZ_MODEL_NAME=$HOPPER PX4_UXRCE_DDS_NS=dreams \
    ../bin/px4 -i 1 -d > /root/log/lunar_dreams.log 2>&1 < /dev/null &
)

# ROS side: lazy sensor bridges (a sensor is only rendered while something
# subscribes to its ROS topic) and the site frame (odometry and TF for both vehicles in one frame).
(
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  # shellcheck disable=SC1091
  source /root/ros2_ws/install/setup.bash
  R=/world/$WORLD/model/$ROVER/link
  H=/world/$WORLD/model/$HOPPER/link
  CFG=/tmp/lunar_bridge.yaml
  : > "$CFG"
  br() {   # gz topic, ROS topic, ROS type, gz type, lazy
    printf -- '- ros_topic_name: "%s"\n  gz_topic_name: "%s"\n  ros_type_name: "%s"\n  gz_type_name: "%s"\n  direction: GZ_TO_ROS\n  lazy: %s\n' \
      "$2" "$1" "$3" "$4" "$5" >> "$CFG"
  }
  cam() {   # gz sensor topic prefix, ROS name
    br "$1/image" "$2/image" sensor_msgs/msg/Image gz.msgs.Image true
    br "$1/camera_info" "$2/camera_info" sensor_msgs/msg/CameraInfo gz.msgs.CameraInfo true
  }
  br /clock /clock rosgraph_msgs/msg/Clock gz.msgs.Clock false
  br /lunar/pad/state /lunar/pad/state std_msgs/msg/String gz.msgs.StringMsg false
  br "$R/velodyne_link/sensor/velodyne/scan/points" /rover/velodyne_points sensor_msgs/msg/PointCloud2 gz.msgs.PointCloudPacked true
  br "$R/base_link/sensor/imu_sensor/imu" /rover/mavros/imu/data_raw sensor_msgs/msg/Imu gz.msgs.IMU false
  br "$H/range_link/sensor/range/scan" /dreams/range sensor_msgs/msg/LaserScan gz.msgs.LaserScan true
  cam "$R/stereo_left_link/sensor/stereo_left" /rover/stereo/left
  cam "$R/stereo_right_link/sensor/stereo_right" /rover/stereo/right
  cam "$R/front_camera_link/sensor/camera" /rover/camera
  cam "$H/down_camera_link/sensor/down_camera" /dreams/down_camera
  cam "$H/fwd_camera_link/sensor/fwd_camera" /dreams/fwd_camera
  setsid nohup ros2 run ros_gz_bridge parameter_bridge \
    --ros-args -r __node:=lunar_bridge -p config_file:="$CFG" \
    > /root/log/lunar_bridge.log 2>&1 < /dev/null &
  setsid nohup python3 $HOME_DIR/ros/site_tf.py > /root/log/lunar_site_tf.log 2>&1 < /dev/null &
  setsid nohup python3 $HOME_DIR/ros/hopper_ctl.py > /root/log/lunar_hopper_ctl.log 2>&1 < /dev/null &
  setsid nohup python3 $HOME_DIR/ros/rover_ctl.py > /root/log/lunar_rover_ctl.log 2>&1 < /dev/null &
  if [ "$NAV_ROVER" = slam ]; then
    setsid nohup python3 $HOME_DIR/ros/slam_ev.py > /root/log/lunar_slam_ev.log 2>&1 < /dev/null &
  fi
  if [ "$NAV_HOPPER" = vo ]; then
    setsid nohup python3 $HOME_DIR/ros/hopper_vo.py > /root/log/lunar_hopper_vo.log 2>&1 < /dev/null &
  fi
)

if [ "$GUI" = 1 ]; then
  desktop_layout.sh || true
  setsid nohup $VGL gz sim -g > /root/log/lunar_gui.log 2>&1 < /dev/null &
  if [ "${LUNAR_HUD:-1}" = 1 ]; then
    (
      set +u
      # shellcheck disable=SC1091
      source /opt/ros/humble/setup.bash
      setsid nohup env LUNAR_NAV_ROVER="$NAV_ROVER" LUNAR_NAV_HOPPER="$NAV_HOPPER" python3 $HOME_DIR/ros/lunar_hud.py \
        > /root/log/lunar_hud.log 2>&1 < /dev/null &
      setsid nohup ros2 run rqt_image_view rqt_image_view /lunar/hud/image > /root/log/lunar_rqt.log 2>&1 < /dev/null &
    )
  fi
fi
command -v lunar_supervisor.sh > /dev/null && lunar_supervisor.sh
echo "lunar south pole started: $ROVER at ($RX, $RY), $HOPPER on its pad (ROS domain $ROS_DOMAIN_ID, gz partition $GZ_PARTITION; nav rover $NAV_ROVER, hopper $NAV_HOPPER)"
