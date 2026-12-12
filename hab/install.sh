#!/bin/bash
# Install the HAB payload into Locutus and hook it into the world launch as
# PX4 instance 2. Does not restart the twin or clear /root/.sim_hold.
set -e
C=${C:-digital-twin-locutus}
HERE=$(cd "$(dirname "$0")" && pwd)

docker exec "$C" mkdir -p /tmp/hab_new/hab_payload
tr -d '\r' < "$HERE/models/hab_payload/model.sdf" > /tmp/hab_install.$$
docker cp /tmp/hab_install.$$ "$C":/tmp/hab_new/hab_payload/model.sdf
tr -d '\r' < "$HERE/models/hab_payload/model.config" > /tmp/hab_install.$$
docker cp /tmp/hab_install.$$ "$C":/tmp/hab_new/hab_payload/model.config
tr -d '\r' < "$HERE/start_hab.sh" > /tmp/hab_install.$$
docker cp /tmp/hab_install.$$ "$C":/tmp/hab_new/start_hab.sh
tr -d '\r' < "$HERE/airframe/22010_gz_hab_payload" > /tmp/hab_install.$$
docker cp /tmp/hab_install.$$ "$C":/tmp/hab_new/22010_gz_hab_payload
tr -d '\r' < "$HERE/offboard_mission.py" > /tmp/hab_install.$$
docker cp /tmp/hab_install.$$ "$C":/tmp/hab_new/offboard_mission.py
tr -d '\r' < "$HERE/hud.py" > /tmp/hab_install.$$
docker cp /tmp/hab_install.$$ "$C":/tmp/hab_new/hud.py
docker cp "$HERE/plugin/HabLift.cc" "$C":/tmp/hab_new/HabLift.cc
docker cp "$HERE/plugin/HabWheels.cc" "$C":/tmp/hab_new/HabWheels.cc
rm -f /tmp/hab_install.$$

docker exec "$C" bash -lc 'set -e
  flags="$(pkg-config --cflags gz-sim8 gz-plugin2 gz-transport13 gz-msgs10) $(pkg-config --libs gz-sim8 gz-plugin2 gz-transport13 gz-msgs10)"
  g++ -shared -fPIC -O2 /tmp/hab_new/HabLift.cc \
    -o /usr/lib/x86_64-linux-gnu/gz-sim-8/plugins/libHabLiftHold.so $flags
  g++ -shared -fPIC -O2 /tmp/hab_new/HabWheels.cc \
    -o /usr/lib/x86_64-linux-gnu/gz-sim-8/plugins/libHabWheels.so $flags
  echo compiled libHabLiftHold.so libHabWheels.so'

docker exec -i "$C" python3 - << 'PY'
import os, shutil, time
from pathlib import Path
sfx = "bak-" + time.strftime("%Y%m%d")
P = Path("/root/PX4-Autopilot")
B = P / "build/px4_sitl_default"
src = Path("/tmp/hab_new")
dst = P / "Tools/simulation/gz/models/hab_payload"
dst.mkdir(parents=True, exist_ok=True)
(B / "etc/init.d-posix/airframes").mkdir(parents=True, exist_ok=True)

def backup(path):
    path = Path(path)
    if path.exists() and not Path(str(path) + "." + sfx).exists():
        shutil.copy2(path, str(path) + "." + sfx)

pairs = [
    (src / "hab_payload/model.sdf", dst / "model.sdf"),
    (src / "hab_payload/model.config", dst / "model.config"),
    (src / "start_hab.sh", Path("/root/start_hab.sh")),
    (src / "22010_gz_hab_payload", P / "ROMFS/px4fmu_common/init.d-posix/airframes/22010_gz_hab_payload"),
    (src / "22010_gz_hab_payload", B / "etc/init.d-posix/airframes/22010_gz_hab_payload"),
    (src / "offboard_mission.py", Path("/root/hab_offboard_mission.py")),
    (src / "hud.py", Path("/root/hab_hud.py")),
]
for a, b in pairs:
    backup(b)
    shutil.copy2(a, b)
os.chmod("/root/start_hab.sh", 0o755)
os.chmod("/root/hab_offboard_mission.py", 0o755)
os.chmod("/root/hab_hud.py", 0o755)
for p in pairs[-2:]:
    os.chmod(p[1], 0o755)

cmake = P / "ROMFS/px4fmu_common/init.d-posix/airframes/CMakeLists.txt"
text = cmake.read_text()
if "22010_gz_hab_payload" not in text:
    anchor = "\t# [22000, 22999] Reserve for custom models\n"
    if anchor not in text:
        raise SystemExit("airframe CMakeLists anchor missing")
    backup(cmake)
    cmake.write_text(text.replace(anchor, "\t22010_gz_hab_payload\n" + anchor, 1))

launch_old = """    rover = ExecuteProcess(
        cmd=['bash', '/root/start_rover.sh'],
        output='screen',
    )
"""
launch_new = launch_old + """
    # Balloon payload, PX4 instance 2, in this same Gazebo world.
    hab = ExecuteProcess(
        cmd=['bash', '/root/start_hab.sh'],
        output='screen',
    )
"""
launches = [
    Path("/root/ros2_ws/install/terrain_mapping_drone_control/share/terrain_mapping_drone_control/launch/terrain_mapping.launch.py"),
    Path("/root/ses598-space-robotics-and-ai-2026/assignments/terrain_mapping_drone_control/launch/terrain_mapping.launch.py"),
]
for launch in launches:
    if not launch.exists():
        print("launch not present:", launch)
        continue
    body = launch.read_text()
    if "start_hab.sh" in body:
        print("launch already starts hab:", launch)
        continue
    if launch_old not in body or "\n        rover,\n" not in body:
        raise SystemExit(f"launch anchor missing: {launch}")
    backup(launch)
    body = body.replace(launch_old, launch_new, 1)
    body = body.replace("\n        rover,\n", "\n        rover,\n        hab,\n", 1)
    launch.write_text(body)
    print("launch starts hab:", launch)

simctl = Path("/usr/local/bin/simctl")
if simctl.exists():
    s = simctl.read_text()
    orig = s
    s = s.replace(
        'TWIN=locutus; INSTANCES="0 1"; NAMES=(kestrel badger);',
        'TWIN=locutus; INSTANCES="0 1 2"; NAMES=(kestrel badger hab);',
    )
    s = s.replace(
        '# PX4 1 via /root/start_rover.sh). stop/restart end that launch and its orphans;',
        '# PX4 1 via /root/start_rover.sh, hab PX4 2 via /root/start_hab.sh). stop/restart\n# end that launch and its orphans;',
    )
    needle = '    show "rover (start_rover)" "$(pgrep -f \'bash /root/start_rover.sh\' | head -1)"\n'
    insert = needle + '    show "hab (start_hab)" "$(pgrep -f \'bash /root/start_hab.sh\' | head -1)"\n'
    if needle in s and 'start_hab.sh\' | head -1)' not in s:
        s = s.replace(needle, insert, 1)
    s = s.replace(
        '"bash /root/start_rover.sh" "mission_supervisor.ground_executor"',
        '"bash /root/start_rover.sh" "bash /root/start_hab.sh" "hab_offboard_mission.py" "mission_supervisor.ground_executor"',
    )
    s = s.replace(
        '"bash /root/start_rover.sh" "bash /root/start_hab.sh" "mission_supervisor.ground_executor"',
        '"bash /root/start_rover.sh" "bash /root/start_hab.sh" "hab_offboard_mission.py" "mission_supervisor.ground_executor"',
    )
    s = s.replace(
        '"bash /root/start_rover.sh" "bash /root/start_hab.sh" "hab_yaw_mission.py" "mission_supervisor.ground_executor"',
        '"bash /root/start_rover.sh" "bash /root/start_hab.sh" "hab_offboard_mission.py" "mission_supervisor.ground_executor"',
    )
    if s != orig:
        backup(simctl)
        simctl.write_text(s)
        print("simctl counts hab as instance 2")
    else:
        print("simctl already counts hab, or its locutus block differs")
else:
    print("no /usr/local/bin/simctl")
print("installed", dst, "/root/start_hab.sh, and airframe 22010")
PY
echo "done — start /root/start_hab.sh once the Locutus world is up"
