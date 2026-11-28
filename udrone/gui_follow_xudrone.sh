#!/bin/bash
# Point the Gazebo GUI camera at xudrone_1 and keep it there.
# CameraTracking reads <follow_target> but leaves track mode at NONE, so a
# config line does not follow. This publishes FOLLOW once the hull is in
# the scene and the GUI has subscribed. Offset is in the hull frame:
# 5 m behind the nose, 2.5 m above the body.
set -u
export GZ_PARTITION="${GZ_PARTITION:-aquatic}"
MSG='track_mode: FOLLOW
follow_target {
  name: "xudrone_1"
}
follow_offset {
  x: -5
  y: 0
  z: 2.5
}
follow_pgain: 0.25'

for _ in $(seq 1 45); do
  if gz model -m xudrone_1 -p 2>/dev/null | grep -q "Name: xudrone_1"; then
    gz topic -t /gui/track -m gz.msgs.CameraTrack -p "$MSG" >/dev/null 2>&1 || true
    if timeout 2 gz topic -e -n 1 -t /gui/currently_tracked 2>/dev/null | grep -q 'name: "xudrone_1"'; then
      echo "gui following xudrone_1"
      exit 0
    fi
  fi
  sleep 2
done
echo "gui follow: xudrone_1 was not confirmed" >&2
exit 1
