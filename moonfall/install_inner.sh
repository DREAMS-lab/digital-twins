#!/bin/bash
# Runs inside the moonfall twin container. Expects the repo subset in $SRC
# (moonfall/, udrone/plugin/, udrone/model/heron/), as unpacked by install.sh.
set -euo pipefail
SRC=${SRC:-/root/digital-twins}
PX4=/root/PX4-Autopilot
LIB=/usr/local/lib/moonfall
GEN=$(mktemp -d)

python3 "$SRC/moonfall/mk_models.py" "$PX4/Tools/simulation/gz/models/x500_base/model.sdf" "$GEN"

for m in moonfall_dreams moonfall_station; do
  rm -rf "$PX4/Tools/simulation/gz/models/$m"
  cp -r "$GEN/models/$m" "$PX4/Tools/simulation/gz/models/"
done
cp "$SRC/moonfall/world/lunar_orbit.sdf" "$PX4/Tools/simulation/gz/worlds/"

AF=4090_gz_moonfall_dreams
cp "$GEN/airframe/$AF" "$PX4/ROMFS/px4fmu_common/init.d-posix/airframes/"
cp "$GEN/airframe/$AF" "$PX4/build/px4_sitl_default/etc/init.d-posix/airframes/"
CM=$PX4/ROMFS/px4fmu_common/init.d-posix/airframes/CMakeLists.txt
grep -q "$AF" "$CM" || sed -i "/px4_add_romfs_files(/a\\	$AF" "$CM"

mkdir -p "$LIB"
FLAGS=$(pkg-config --cflags --libs gz-sim8 gz-plugin2 gz-transport13 gz-msgs10)
# shellcheck disable=SC2086
g++ -O2 -std=c++17 -shared -fPIC -o "$LIB/libmoonfall-dynamics-system.so" \
  "$SRC/moonfall/plugin/MoonfallDynamics.cc" $FLAGS
# shellcheck disable=SC2086
g++ -O2 -std=c++17 -shared -fPIC -o "$LIB/libmoonfall-marker-system.so" \
  "$SRC/moonfall/plugin/MoonfallMarker.cc" $FLAGS
# shellcheck disable=SC2086
g++ -O2 -std=c++17 -shared -fPIC -o "$LIB/libgz-sim-link-attacher-system.so" \
  "$SRC/udrone/plugin/LinkAttacher.cc" $FLAGS

install -m 755 "$SRC/moonfall/start_moonfall.sh" /usr/local/bin/start_moonfall.sh
install -m 755 "$SRC/moonfall/stop_moonfall.sh" /usr/local/bin/stop_moonfall.sh
install -m 755 "$SRC/moonfall/moonfall_supervisor.sh" /usr/local/bin/moonfall_supervisor.sh
install -m 755 "$SRC/moonfall/supervisor_loop.sh" /usr/local/bin/moonfall_supervisor_loop.sh
install -m 755 "$SRC/moonfall/hud_restart.sh" /usr/local/bin/moonfall_hud.sh
rm -rf "$GEN"
# The image's cv2 was built for NumPy 1 and does not import under its pip NumPy 2.
python3 -c "import cv2; cv2.aruco.ArucoDetector" 2>/dev/null ||
  pip3 install -q "opencv-contrib-python-headless==4.10.0.84"
mkdir -p /root/moonfall
rm -rf /root/moonfall/behaviours /root/moonfall/registry
cp -r "$SRC/moonfall/behaviours" "$SRC/moonfall/registry" /root/moonfall/
install -m 755 "$SRC/moonfall/run_dock.sh" /root/moonfall/dock.sh
moonfall_supervisor.sh --restart
echo "moonfall installed: $(ls $LIB)"
