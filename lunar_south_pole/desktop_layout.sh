#!/bin/bash
# Lay out the twin's windows on the VNC desktop: Gazebo on the left, the HUD
# (rqt_image_view on /lunar/hud/image) as a full-height column on the right.
# Openbox per-application rules, so they hold for windows opened later and
# follow the desktop size (it resizes with the browser).
#   desktop_layout.sh   (idempotent; replaces its own block in lxde-rc.xml)
set -euo pipefail
RC=/root/.config/openbox/lxde-rc.xml
[ -f "$RC" ] || exit 0
python3 - "$RC" <<'PY'
import re, sys
rc = sys.argv[1]
s = open(rc).read()
block = """<!-- lunar-twin windows -->
<application name="gz-sim-gui">
  <position force="yes"><x>0</x><y>0</y></position>
  <size><width>64%</width><height>95%</height></size>
  <maximized>no</maximized>
</application>
<application name="rqt_image_view">
  <position force="yes"><x>-0</x><y>0</y></position>
  <size><width>36%</width><height>95%</height></size>
  <maximized>no</maximized>
</application>
<!-- /lunar-twin windows -->
"""
s = re.sub(r"<!-- lunar-twin windows -->.*?<!-- /lunar-twin windows -->\n", "", s, flags=re.S)
s = s.replace("<applications>\n", "<applications>\n" + block, 1)
open(rc, "w").write(s)
PY
DISPLAY=${DISPLAY:-:1} openbox --reconfigure 2>/dev/null || true
