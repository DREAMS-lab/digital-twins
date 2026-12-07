#!/bin/bash
# cam.sh pose X Y Z ROLL PITCH YAW          : move the GUI camera, no tracking
# cam.sh track X Y Z TARGET TX TY TZ        : camera fixed at X Y Z, keeps looking at TARGET + T
# cam.sh follow TARGET FX FY FZ TX TY TZ    : camera follows TARGET at offset F, looking at TARGET + T
export GZ_PARTITION=lunar_south_pole
q() { python3 -c "import math,sys; r,p,y=map(float,sys.argv[1:]); cr,sr,cp,sp,cy,sy=math.cos(r/2),math.sin(r/2),math.cos(p/2),math.sin(p/2),math.cos(y/2),math.sin(y/2); print(f'x: {sr*cp*cy-cr*sp*sy}, y: {cr*sp*cy+sr*cp*sy}, z: {cr*cp*sy-sr*sp*cy}, w: {cr*cp*cy+sr*sp*sy}')" "$@"; }
case $1 in
  pose)
    gz topic -t /gui/track -m gz.msgs.CameraTrack -p "track_mode: NONE"
    gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera --reptype gz.msgs.Boolean --timeout 3000 \
      --req "pose: {position: {x: $2, y: $3, z: $4}, orientation: {$(q "$5" "$6" "$7")}}" > /dev/null ;;
  track)
    gz topic -t /gui/track -m gz.msgs.CameraTrack -p "track_mode: NONE"
    gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera --reptype gz.msgs.Boolean --timeout 3000 \
      --req "pose: {position: {x: $2, y: $3, z: $4}, orientation: {w: 1}}" > /dev/null
    sleep 1
    gz topic -t /gui/track -m gz.msgs.CameraTrack -p "track_mode: TRACK, track_target: {name: \"$5\"}, track_offset: {x: $6, y: $7, z: $8}, track_pgain: ${PGAIN:-0.2}" ;;
  follow)
    gz topic -t /gui/track -m gz.msgs.CameraTrack -p "track_mode: FOLLOW_LOOK_AT, follow_target: {name: \"$2\"}, follow_offset: {x: $3, y: $4, z: $5}, track_target: {name: \"$2\"}, track_offset: {x: $6, y: $7, z: $8}, follow_pgain: ${FGAIN:-0.05}, track_pgain: ${PGAIN:-0.2}" ;;
esac
