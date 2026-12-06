#!/bin/bash
# shot_cam.sh X Y Z TARGET TX TY TZ : put the GUI camera at (X,Y,Z) and keep it looking at TARGET + T
export GZ_PARTITION=moonfall
gz topic -t /gui/track -m gz.msgs.CameraTrack -p "track_mode: NONE"
gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera --reptype gz.msgs.Boolean --timeout 3000 \
  --req "pose: {position: {x: $1, y: $2, z: $3}, orientation: {w: 1}}" > /dev/null
sleep 1.5
gz topic -t /gui/track -m gz.msgs.CameraTrack -p "track_mode: TRACK, track_target: {name: \"$4\"}, track_offset: {x: $5, y: $6, z: $7}, track_pgain: ${PGAIN:-0.1}"
