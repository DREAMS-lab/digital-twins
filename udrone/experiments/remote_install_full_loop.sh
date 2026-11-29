#!/usr/bin/env bash
set -euo pipefail
cd /tmp
rm -rf coral_full_loop_stage
mkdir -p coral_full_loop_stage
tar -xf /tmp/coral_full_loop.tar -C coral_full_loop_stage
# strip CRLF from shell scripts
sed -i 's/\r$//' coral_full_loop_stage/experiments/*.sh || true

# sync into checkouts
cp -a coral_full_loop_stage/behaviours/. "$HOME/digital-twins/udrone/behaviours/"
cp -a coral_full_loop_stage/experiments/. "$HOME/digital-twins/udrone/experiments/"
cp -a coral_full_loop_stage/deploy/. "$HOME/dreams_llm_ros2/deploy/"

echo "=== offline tests ==="
cd "$HOME/digital-twins/udrone/behaviours" && python3 test_theta.py
cd "$HOME/dreams_llm_ros2/deploy" && python3 test_boat_circle_phrase.py && python3 test_full_mission_phrase.py
python3 - <<'PY'
import sys
sys.path.insert(0, "/home/jdas/digital-twins/udrone/experiments")
import episode_rank as er
assert er.sign_test_p(15, 20) < 0.05
assert er.sign_test_p(14, 20) > 0.05
print("episode_rank ok")
PY

bash "$HOME/digital-twins/udrone/experiments/deploy_full_loop.sh" "$HOME/digital-twins"
