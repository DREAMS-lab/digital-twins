#!/usr/bin/env bash
set -euo pipefail
sed -i 's/\r$//' /tmp/regtest_src/udrone/experiments/mission_kiwanis_circle.py
cp /tmp/regtest_src/udrone/experiments/mission_kiwanis_circle.py /home/jdas/digital-twins/udrone/experiments/
docker cp /tmp/regtest_src/udrone/experiments/mission_kiwanis_circle.py \
  digital-twin-aquatic:/root/udrone_boat/experiments/
docker exec digital-twin-aquatic bash -lc '
  set +u; source /opt/ros/humble/setup.bash; source /root/ros2_ws/install/setup.bash; set -u
  cd /root/udrone_boat/experiments
  python3 -m py_compile mission_kiwanis_circle.py
  python3 - <<EOF
import sys
sys.path.insert(0, ".")
import mission_kiwanis_circle as m
import skill_registry as r
print("theta_hash", m.theta_hash())
print("incumbent ", r.load_incumbent()["theta_sha256"])
print("full ", [s[0] for s in m.auv_lane(False)])
print("short", [s[0] for s in m.auv_lane(True)])
EOF
'
