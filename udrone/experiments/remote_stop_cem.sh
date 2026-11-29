#!/usr/bin/env bash
# Stop every CoRAL campaign runner on the host and any episode in aquatic;
# leave the sim running and the live theta.json at the registry incumbent.
CTR=digital-twin-aquatic
echo "== host runners"
for pat in hoop_cem_host remote_hoop_paired_go pilot_then_cem_host remote_resume_pilot_cem remote_noise_floor remote_paired_wait; do
  for p in $(pgrep -f "$pat" || true); do
    [ "$p" = "$$" ] && continue
    echo "kill $p $(ps -o args= -p $p | cut -c1-100)"; kill "$p" 2>/dev/null || true
  done
done
sleep 2
for p in $(pgrep -f "hoop_cem_host|pilot_then_cem_host" || true); do kill -9 "$p" 2>/dev/null || true; done
for p in $(pgrep -f "docker exec.*(mission_kiwanis_circle|simctl restart)" || true); do kill "$p" 2>/dev/null || true; done

echo "== container episodes"
docker exec "$CTR" bash -lc '
  for pat in "mission_kiwanis_circle.py" "cem_prepare_gen.py" "cem_finalize_gen.py" "simctl restart"; do
    for p in $(pgrep -f "$pat" || true); do echo "kill $p $pat"; kill "$p" 2>/dev/null || true; done
  done
  sleep 2
  set +u; source /opt/ros/humble/setup.bash; source /root/ros2_ws/install/setup.bash; set -u
  export ROS_DOMAIN_ID=84
  timeout 8 ros2 topic pub --once /coral/command std_msgs/msg/String "{data: \"{\\\"type\\\": \\\"abort\\\", \\\"id\\\": \\\"stop-cem\\\"}\"}" >/dev/null 2>&1 || true
  cd /root/udrone_boat/behaviours && python3 skill_registry.py install
  sleep 3
  echo "status: $(timeout 4 ros2 topic echo /coral/status --once 2>/dev/null | sed -n "s/.*data: //p" | cut -c1-200)"
  pgrep -af "run_hoop|run_rendezvous|run_approach|mission_kiwanis" | grep -v pgrep || echo "no skill runners"
'
echo "== remaining host runners"
pgrep -af "hoop_cem_host|pilot_then_cem|noise_floor|mission_kiwanis" | grep -v pgrep || echo none
echo "== last log lines"
tail -4 /tmp/coral_hoop_paired_g01_20261129.log
exit 0
