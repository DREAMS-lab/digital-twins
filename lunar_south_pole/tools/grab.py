#!/usr/bin/env python3
"""Save one frame from a Gazebo camera topic as PNG and print its statistics.

    grab.py NAME [OUT.png]      NAME: stereo_left stereo_right front down fwd, or a gz topic

16 bit frames (the stereo pair) are written as 16 bit PNG, plus OUT_view.png,
an 8 bit copy with a display gamma, and the count of distinct levels is
printed (more than 256 means the extra depth is real).
Needs GZ_PARTITION=lunar_south_pole in the environment.
"""
import os
import sys
import time

import numpy as np
from PIL import Image

os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")
os.environ.setdefault("GZ_PARTITION", "lunar_south_pole")
from gz.msgs10.image_pb2 import Image as GzImage  # noqa: E402
from gz.transport13 import Node  # noqa: E402

W = "/world/lunar_south_pole/model"
TOPICS = {
    "stereo_left": f"{W}/lunar_rover_0/link/stereo_left_link/sensor/stereo_left/image",
    "stereo_right": f"{W}/lunar_rover_0/link/stereo_right_link/sensor/stereo_right/image",
    "front": f"{W}/lunar_rover_0/link/front_camera_link/sensor/camera/image",
    "down": f"{W}/moonfall_hopper_1/link/down_camera_link/sensor/down_camera/image",
    "fwd": f"{W}/moonfall_hopper_1/link/fwd_camera_link/sensor/fwd_camera/image",
}


def main():
    name = sys.argv[1]
    topic = TOPICS.get(name, name)
    out = sys.argv[2] if len(sys.argv) > 2 else f"/tmp/{name.strip('/').replace('/', '_')}.png"
    got = []
    node = Node()
    node.subscribe(GzImage, topic, lambda m: got.append(m) if not got else None)
    t0 = time.time()
    while not got and time.time() - t0 < 20:
        time.sleep(0.05)
    if not got:
        raise SystemExit(f"no image on {topic}")
    m = got[0]
    bpp = len(m.data) // (m.width * m.height)
    fmt = m.pixel_format_type
    if bpp == 2:      # L16
        a = np.frombuffer(m.data, dtype=np.uint16).reshape(m.height, m.width)
        Image.fromarray(a).save(out)
        view = (np.clip(a / 65535.0, 0, 1) ** (1 / 2.2) * 255).astype(np.uint8)
        Image.fromarray(view).save(out.replace(".png", "_view.png"))
        print(f"{name}: {m.width}x{m.height} 16 bit (format {fmt}), {len(np.unique(a))} distinct levels, "
              f"min {a.min()} median {int(np.median(a))} max {a.max()}, "
              f"{(a >= 65535).mean() * 100:.1f}% saturated, {(a < 64).mean() * 100:.1f}% below 0.1% -> {out}")
    else:
        a = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.width, bpp)
        Image.fromarray(a.squeeze()).save(out)
        print(f"{name}: {m.width}x{m.height} 8 bit x{bpp} (format {fmt}), min {a.min()} median "
              f"{int(np.median(a))} max {a.max()}, {(a >= 255).mean() * 100:.1f}% saturated -> {out}")


if __name__ == "__main__":
    main()
