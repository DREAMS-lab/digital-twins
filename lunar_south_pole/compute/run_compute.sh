#!/bin/bash
# Rover compute sidecar for the lunar twin, the Locutus badger recipe: earth-rover compute/mapping
# (rover_mapper.py: KISS-ICP + gyro + GTSAM pose graph, GPS-denied here; explorer.py: RRT* frontier
# exploration) in the rover-compute:mapping-gpu image (ROS Jazzy), bridged to the Humble twin by a
# zenoh pair. All four containers share the twin's network namespace; recreate them after the twin is
# recreated. UDP only: they share a network namespace but not /dev/shm.
#   run_compute.sh [twin container] [state dir]      run on the docker host
#   state dir (default ~/twins/lunar-compute) holds mapping/ (a checkout of earth-rover
#   compute/mapping with gps:=false support) and gets the generated mapper.yaml
# Stop: docker rm -f lunar-mapper lunar-explorer zenoh-lunar-twin zenoh-lunar-compute
set -euo pipefail
TWIN=${1:-digital-twin-lunar-south-pole}
D=${2:-$HOME/twins/lunar-compute}
HERE=$(cd "$(dirname "$0")" && pwd)
Z=eclipse/zenoh-bridge-ros2dds:1.10.1
IMG=rover-compute:mapping-gpu
[ -f "$D/mapping/rover_mapper.py" ] || { echo "no $D/mapping/rover_mapper.py" >&2; exit 1; }
grep -q "initial_pose" "$D/mapping/rover_mapper.py" || { echo "$D/mapping has no gps:=false support" >&2; exit 1; }
cp "$HERE"/zenoh-twin.json5 "$HERE"/zenoh-compute.json5 "$D"/

# the map frame is the site frame: start the graph at the rover's spawn
read -r X Y Z0 YAW <<<"$(docker exec "$TWIN" python3 -c '
import json; s = json.load(open("/root/lunar_south_pole/terrain/site.json"))["spawn"]
print(s["x"], s["y"], s["z"], s["yaw"])')"
for f in mapper explorer; do
  sed -e "s/@X@/$X/" -e "s/@Y@/$Y/" -e "s/@Z@/$Z0/" -e "s/@YAW@/$YAW/" "$HERE/$f.yaml.in" > "$D/$f.yaml"
done

docker rm -f lunar-mapper lunar-explorer zenoh-lunar-twin zenoh-lunar-compute >/dev/null 2>&1 || true
NET=(--network "container:$TWIN")
docker run -d --name zenoh-lunar-twin --restart unless-stopped "${NET[@]}" \
  -e ROS_DISTRO=humble -e RUST_LOG=warn -v "$D/zenoh-twin.json5:/config.json5:ro" $Z -c /config.json5 >/dev/null
docker run -d --name zenoh-lunar-compute --restart unless-stopped "${NET[@]}" \
  -e ROS_DISTRO=jazzy -e RUST_LOG=warn -v "$D/zenoh-compute.json5:/config.json5:ro" $Z -c /config.json5 >/dev/null
COMMON=("${NET[@]}" --restart unless-stopped -e ROS_DOMAIN_ID=74 -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4
        -v "$D/mapping:/mapping:ro" --entrypoint bash)
docker run -d --name lunar-mapper "${COMMON[@]}" --cpus 6 --memory 6g \
  -v "$D/mapper.yaml:/config/mapper.yaml:ro" $IMG \
  -lc 'source /opt/ros/jazzy/setup.bash; exec python3 /mapping/rover_mapper.py --ros-args --params-file /config/mapper.yaml' >/dev/null
# explorer in service mode: idle until a session arrives on /rover/explore/command. Both exit on a
# simulation reset (sim time going back) and come back fresh through the restart policy.
docker run -d --name lunar-explorer "${COMMON[@]}" --cpus 4 --memory 4g --runtime nvidia --gpus device=1 \
  -v "$D/explorer.yaml:/config/explorer.yaml:ro" $IMG \
  -lc 'source /opt/ros/jazzy/setup.bash; cd /mapping; exec python3 explorer.py --ros-args --params-file /config/explorer.yaml' >/dev/null
echo "rover compute up beside $TWIN: mapper starts at site ($X, $Y) yaw $YAW"
docker ps --filter name=lunar-mapper --filter name=lunar-explorer --filter name=zenoh-lunar --format '{{.Names}} {{.Status}}'
