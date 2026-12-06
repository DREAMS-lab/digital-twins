#!/usr/bin/env python3
"""Spawn fixed "photographer" cameras into the running lunar_orbit world and save their
frames once a second, named by sim time (for figures; not part of the experiment).

    report_cams.py OUT_DIR SECONDS

Cameras look at the station from the sunlit side: "wide" from above with the Moon
below, "close" from below the port at three-quarter view.
"""
import math
import os
import subprocess
import sys
import tempfile
import time

import numpy as np

os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")
from gz.transport13 import Node  # noqa: E402
from gz.msgs10.image_pb2 import Image  # noqa: E402
from PIL import Image as PILImage  # noqa: E402

from moonfall_common import Truth  # noqa: E402

# name: (camera position, look-at point, horizontal fov)
CAMS = {
    "wide": ((2.4, -2.4, 0.6), (0.0, 0.0, -0.75), 0.95),
    "close": ((0.62, -0.62, -0.52), (0.0, 0.0, -0.12), 0.95),
}


def look_rpy(eye, at):
    dx, dy, dz = (a - e for a, e in zip(at, eye))
    return 0.0, -math.atan2(dz, math.hypot(dx, dy)), math.atan2(dy, dx)


def sdf(name, eye, at, fov):
    r, p, y = look_rpy(eye, at)
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="report_cam_{name}">
    <static>true</static>
    <pose>{eye[0]} {eye[1]} {eye[2]} {r} {p} {y}</pose>
    <link name="link">
      <sensor name="cam" type="camera">
        <always_on>1</always_on>
        <update_rate>2</update_rate>
        <camera>
          <horizontal_fov>{fov}</horizontal_fov>
          <image><width>1280</width><height>800</height><format>R8G8B8</format></image>
          <clip><near>0.05</near><far>10000</far></clip>
        </camera>
      </sensor>
    </link>
  </model>
</sdf>
"""


def main():
    out, seconds = sys.argv[1], float(sys.argv[2])
    os.makedirs(out, exist_ok=True)
    for name, (eye, at, fov) in CAMS.items():
        path = os.path.join(tempfile.gettempdir(), f"report_cam_{name}.sdf")
        open(path, "w").write(sdf(name, eye, at, fov))
        subprocess.run(["gz", "service", "-s", "/world/lunar_orbit/create", "--reqtype", "gz.msgs.EntityFactory",
                        "--reptype", "gz.msgs.Boolean", "--timeout", "5000", "--req", f'sdf_filename: "{path}"'],
                       check=False)
    truth = Truth(["moonfall_station_0"])
    node = Node()
    last = {}
    for name in CAMS:
        topic = f"/world/lunar_orbit/model/report_cam_{name}/link/link/sensor/cam/image"
        node.subscribe(Image, topic, (lambda n: (lambda m: last.__setitem__(n, m)))(name))
    t_end = time.time() + seconds
    next_t = time.time()
    while time.time() < t_end:
        time.sleep(0.05)
        if time.time() < next_t:
            continue
        next_t += 1.0
        s = truth.get("moonfall_station_0")
        if s is None:
            continue
        for name, m in list(last.items()):
            img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
            PILImage.fromarray(img).save(f"{out}/{name}_{s['t']:08.2f}.png")
    print("saved", len(os.listdir(out)), flush=True)


if __name__ == "__main__":
    main()
