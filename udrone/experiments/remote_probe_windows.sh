#!/usr/bin/env bash
set -euo pipefail
docker exec digital-twin-aquatic bash -lc '
export DISPLAY=:1.0
which xwininfo xdotool wmctrl 2>/dev/null || true
xwininfo -root -tree 2>/dev/null | grep -iE "gazebo|gz |rqt|hud|OpenGL" | head -40 || true
# try a one-shot viewport grab
mkdir -p /tmp/view_probe
import -window root -crop 1240x900+0+0 /tmp/view_probe/root.png 2>&1 | tail -5
ls -la /tmp/view_probe/root.png
file /tmp/view_probe/root.png
# identify window ids if possible
python3 - <<PY
import subprocess, re
try:
    out = subprocess.check_output(["xwininfo","-root","-tree"], text=True, stderr=subprocess.DEVNULL)
except Exception as e:
    print("xwininfo fail", e); raise SystemExit
for line in out.splitlines():
    if re.search(r"gazebo|Gazebo|gz sim", line, re.I):
        print(line[:160])
PY
'
