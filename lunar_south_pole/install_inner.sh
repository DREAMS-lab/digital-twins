#!/bin/bash
# Runs inside the lunar south pole twin container. Expects the repo subset in
# $SRC (lunar_south_pole/, moonfall/mk_models.py, moonfall/plugin/,
# udrone/plugin/, badger/models/earth_rover, badger/airframe), as unpacked by
# install.sh.
#   LUNAR_MODEL_ARGS    extra mk_models.py arguments, e.g. "--no-sim-odometry"
#   LUNAR_TERRAIN_ARGS  extra make_terrain.py arguments, e.g. "--sun-az 225"
#   LUNAR_KEEP_TERRAIN  1 = keep the terrain already in /root/lunar_south_pole
set -euo pipefail
SRC=${SRC:-/root/digital-twins}
PACK=$SRC/lunar_south_pole
PX4=/root/PX4-Autopilot
LIB=/usr/local/lib/lunar_south_pole
HOME_DIR=/root/lunar_south_pole
GEN=$(mktemp -d)

# shellcheck disable=SC2086
python3 "$PACK/mk_models.py" "$PX4/Tools/simulation/gz/models/x500_base/model.sdf" \
  "$SRC/badger/models/earth_rover" "$GEN" ${LUNAR_MODEL_ARGS:-}
for m in lunar_rover moonfall_hopper; do
  rm -rf "$PX4/Tools/simulation/gz/models/$m"
  cp -r "$GEN/models/$m" "$PX4/Tools/simulation/gz/models/"
done
CM=$PX4/ROMFS/px4fmu_common/init.d-posix/airframes/CMakeLists.txt
for AF in 4025_gz_lunar_rover 4091_gz_moonfall_hopper; do
  cp "$GEN/airframe/$AF" "$PX4/ROMFS/px4fmu_common/init.d-posix/airframes/"
  cp "$GEN/airframe/$AF" "$PX4/build/px4_sitl_default/etc/init.d-posix/airframes/"
  grep -q "$AF" "$CM" || sed -i "/px4_add_romfs_files(/a\\	$AF" "$CM"
done

mkdir -p "$HOME_DIR/ros"
cp "$GEN/sensors.json" "$HOME_DIR/"
# The DeepGIS moon app's lunar base (fetched once from its public model store, kept in source.glb).
python3 -c "import trimesh" 2>/dev/null || pip3 install -q "trimesh==4.11.5"
if [ ! -f "$HOME_DIR/moonbase/footprint.json" ]; then
  python3 "$PACK/moonbase/mk_moonbase.py" "$HOME_DIR/moonbase"
fi
if [ "${LUNAR_KEEP_TERRAIN:-0}" != 1 ] || [ ! -f "$HOME_DIR/terrain/site.json" ] ||
   ! grep -q '"moonbase": {' "$HOME_DIR/terrain/site.json"; then
  # shellcheck disable=SC2086
  python3 "$PACK/terrain/make_terrain.py" --out "$HOME_DIR/terrain" ${LUNAR_TERRAIN_ARGS:-}
fi
cp "$HOME_DIR/terrain/lunar_south_pole.sdf" "$PX4/Tools/simulation/gz/worlds/"

mkdir -p "$LIB"
FLAGS=$(pkg-config --cflags --libs gz-sim8 gz-plugin2 gz-transport13 gz-msgs10)
# shellcheck disable=SC2086
g++ -O2 -std=c++17 -shared -fPIC -o "$LIB/liblunar-gravity-system.so" "$PACK/plugin/LunarGravity.cc" $FLAGS
# shellcheck disable=SC2086
g++ -O2 -std=c++17 -shared -fPIC -o "$LIB/libmoonfall-dynamics-system.so" \
  "$SRC/moonfall/plugin/MoonfallDynamics.cc" $FLAGS
# shellcheck disable=SC2086
g++ -O2 -std=c++17 -shared -fPIC -o "$LIB/libgz-sim-link-attacher-system.so" \
  "$SRC/udrone/plugin/LinkAttacher.cc" $FLAGS

install -m 755 "$PACK/start_lunar.sh" /usr/local/bin/start_lunar.sh
install -m 755 "$PACK/stop_lunar.sh" /usr/local/bin/stop_lunar.sh
install -m 755 "$PACK/desktop_layout.sh" /usr/local/bin/desktop_layout.sh
cp "$PACK"/ros/*.py "$HOME_DIR/ros/"
mkdir -p "$HOME_DIR/tools" && cp "$PACK"/tools/* "$HOME_DIR/tools/"
# The LLM stack's door: the southpole mission supervisor and its skill registry.
rm -rf "$HOME_DIR/ops" "$HOME_DIR/registry"
cp -r "$PACK/ops" "$PACK/registry" "$HOME_DIR/"
install -m 755 "$PACK/ops/lunar_supervisor.sh" /usr/local/bin/lunar_supervisor.sh
install -m 755 "$PACK/ops/supervisor_loop.sh" /usr/local/bin/lunar_supervisor_loop.sh
lunar_supervisor.sh --restart
rm -rf "$GEN"
# The image's cv2 was built for NumPy 1 and does not import under its pip NumPy 2.
python3 -c "import cv2; cv2.aruco.ArucoDetector" 2>/dev/null ||
  pip3 install -q "opencv-contrib-python-headless==4.10.0.84"
echo "lunar south pole installed: $(ls $LIB | tr '\n' ' ')"
