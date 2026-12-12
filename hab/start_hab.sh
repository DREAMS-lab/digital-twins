#!/bin/bash
# hab, the balloon payload (model hab_payload): PX4 instance 2 in the Locutus
# Gazebo world. Instance 0 is kestrel (x500_gimbal), instance 1 is badger
# (earth_rover). Every topic is rooted at the callsign.
#   px4_relay (ns /hab)   /hab/fmu/out/* -> /hab/px4/*
#   camera                gz camera -> /hab/camera/image, /hab/camera/camera_info
#   hab_hud               /hab/hud/image  (camera plus the debug panel)
#   hab_offboard_mission  points yaw and the camera at the rover. The balloon
#                         hovers until that aim holds, then climbs
#                         (log /root/log/hab_offboard.log)
# The relay stays inside this container. zenoh-locutus does not yet carry /hab.
ROBOT=hab
if pgrep -f "[b]in/px4 -i 2" >/dev/null; then
  echo "hab px4 already running"
  exit 0
fi
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash
cd /root/PX4-Autopilot/build/px4_sitl_default/rootfs
. ./gz_env.sh
ready=0
for _ in $(seq 1 90); do
  if gz topic -l 2>/dev/null | grep -q '^/world/default/clock$'; then
    ready=1
    break
  fi
  sleep 1
done
if [ "$ready" != 1 ]; then
  echo "ERROR hab: /world/default/clock never appeared" >&2
  exit 1
fi

MODEL=hab_payload_2
gz service -s /world/default/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean \
  --timeout 3000 --req "name: \"$MODEL\" type: MODEL" >/dev/null 2>&1

export ROS_DOMAIN_ID=53
children=()
cleanup() {
  for pid in "${children[@]}"; do kill "$pid" 2>/dev/null; done
  pkill -f "[b]in/px4 -i 2" 2>/dev/null
}
trap cleanup EXIT INT TERM

ros2 run mission_supervisor px4_relay --ros-args -r __node:=px4_relay -r __ns:=/$ROBOT &
children+=($!)

mkdir -p /root/log
: > /root/log/hab_offboard.log
: > /root/log/hab_hud.log
# Instance 2 is MAV_SYS_ID 3.
python3 /root/hab_offboard_mission.py --ns "$ROBOT" --sysid 3 --world default --model "$MODEL" \
  --track earth_rover_1 >> /root/log/hab_offboard.log 2>&1 &
children+=($!)

CAM=/world/default/model/$MODEL/link/camera_link/sensor/camera
ros2 run ros_gz_bridge parameter_bridge \
  "$CAM/image@sensor_msgs/msg/Image[gz.msgs.Image" \
  "$CAM/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo" \
  --ros-args -r __node:=camera_bridge -r __ns:=/$ROBOT -p lazy:=true \
  -r "$CAM/image:=/$ROBOT/camera/image" -r "$CAM/camera_info:=/$ROBOT/camera/camera_info" &
children+=($!)

pkill -f '[h]ab_hud.py' 2>/dev/null || true
python3 /root/hab_hud.py --ns "$ROBOT" --world default --model "$MODEL" \
  --track earth_rover_1 >> /root/log/hab_hud.log 2>&1 &
children+=($!)

# The twin launch exports PX4_UXRCE_DDS_NS=kestrel for instance 0.
export PX4_UXRCE_DDS_NS=$ROBOT
export PX4_SYS_AUTOSTART=22010
export PX4_SIM_MODEL=gz_hab_payload
export PX4_GZ_WORLD=default
export PX4_GZ_NO_FOLLOW=1
# Body centre. The 40 cm body then hangs with its base near 1.0 m, clear of the scarp.
export PX4_GZ_MODEL_POSE="5,-6,1.20,0,0,0"
../bin/px4 -i 2 -d
