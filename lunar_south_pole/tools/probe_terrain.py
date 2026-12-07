#!/usr/bin/env python3
"""Check that Gazebo's terrain is where height.npy says it is.

Starts a headless copy of the world (no rocks, no vehicles, Earth gravity so it
is quick) with plumb probes at a spread of points: each is a small sphere on a
vertical rail, so it comes to rest on the collision surface exactly below its
start, and carries a one-ray lidar pointing down, which measures the rendered
surface. Prints both against height.npy. All three must agree: the heightmap
image is scaled and flipped by Gazebo's loaders, differently for physics and
rendering, and a mismatch puts the wheels under the ground the cameras see.

Run inside the container with the twin stopped:  probe_terrain.py
"""
import os
import re
import subprocess
import time

import numpy as np

os.environ["GZ_PARTITION"] = "lunar_probe"
os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")
from gz.msgs10.laserscan_pb2 import LaserScan  # noqa: E402
from gz.msgs10.pose_v_pb2 import Pose_V  # noqa: E402
from gz.transport13 import Node  # noqa: E402

HOME_DIR = "/root/lunar_south_pole"
PX4 = "/root/PX4-Autopilot"
POINTS = [(0, 0), (100, 60), (-100, 60), (100, -60), (-150, -120), (200, 200), (-200, 200),
          (200, -200), (-200, -200), (-37, -49), (240, 10), (-10, 240), (-240, -30), (30, -240)]
TOP = 60.0


def probe(i, x, y):
    return f"""
    <model name="probe_{i}">
      <pose>{x} {y} {TOP} 0 0 0</pose>
      <joint name="fix" type="fixed"><parent>world</parent><child>rail</child></joint>
      <link name="rail">
        <inertial><mass>1</mass><inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia></inertial>
        <sensor name="ray" type="gpu_lidar">
          <pose>0 0 0 0 1.5707963 0</pose>
          <topic>/probe/{i}/scan</topic>
          <lidar>
            <scan><horizontal><samples>1</samples><min_angle>0</min_angle><max_angle>0</max_angle></horizontal>
                  <vertical><samples>1</samples><min_angle>0</min_angle><max_angle>0</max_angle></vertical></scan>
            <range><min>0.5</min><max>300</max></range>
          </lidar>
          <always_on>1</always_on><update_rate>2</update_rate>
        </sensor>
      </link>
      <link name="bob_{i}">
        <inertial><mass>1</mass><inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia></inertial>
        <collision name="c"><geometry><sphere><radius>0.05</radius></sphere></geometry></collision>
      </link>
      <joint name="slide" type="prismatic"><parent>rail</parent><child>bob_{i}</child>
        <axis><xyz>0 0 1</xyz><limit><lower>-500</lower><upper>1</upper></limit><dynamics><damping>2.0</damping></dynamics></axis>
      </joint>
    </model>"""


RASTER = {"x": -100.0, "y": 60.0, "z": 40.0, "n": 181, "half": 0.25}


def raster():
    """A lidar looking straight down at a patch with relief: a dense check of
    where the rendered surface sits horizontally."""
    r = RASTER
    return f"""
    <model name="raster">
      <static>true</static>
      <pose>{r["x"]} {r["y"]} {r["z"]} 0 0 0</pose>
      <link name="link">
        <sensor name="grid" type="gpu_lidar">
          <pose>0 0 0 0 1.5707963 0</pose>
          <topic>/probe/raster/scan</topic>
          <lidar>
            <scan><horizontal><samples>{r["n"]}</samples><min_angle>{-r["half"]}</min_angle><max_angle>{r["half"]}</max_angle></horizontal>
                  <vertical><samples>{r["n"]}</samples><min_angle>{-r["half"]}</min_angle><max_angle>{r["half"]}</max_angle></vertical></scan>
            <range><min>0.5</min><max>300</max></range>
          </lidar>
          <always_on>1</always_on><update_rate>1</update_rate>
        </sensor>
      </link>
    </model>"""


def raster_shift(scan, z):
    """Horizontal shift (m) of the rendered surface that best explains the scan."""
    r = RASTER
    n = r["n"]
    rng = np.array(scan.ranges).reshape(scan.vertical_count, scan.count)
    a = scan.angle_min + np.arange(scan.count) * scan.angle_step
    e = scan.vertical_angle_min + np.arange(scan.vertical_count) * scan.vertical_angle_step
    aa, ee = np.meshgrid(a, e)
    # Sensor x points down (pitch 90 deg): sensor (x, y, z) = world (-z, y, x).
    x = r["x"] + rng * np.sin(ee)
    y = r["y"] + rng * np.cos(ee) * np.sin(aa)
    zz = r["z"] - rng * np.cos(ee) * np.cos(aa)
    ok = np.isfinite(rng)
    from scipy import ndimage
    best = (1e9, 0.0, 0.0)
    for dx in np.arange(-1.0, 1.001, 0.0625):
        for dy in np.arange(-1.0, 1.001, 0.0625):
            h = ndimage.map_coordinates(z, [(y[ok] - dy + 256) / 0.25, (x[ok] - dx + 256) / 0.25], order=1)
            err = float(np.sqrt(np.mean((zz[ok] - h) ** 2)))
            if err < best[0]:
                best = (err, dx, dy)
    h0 = ndimage.map_coordinates(z, [(y[ok] + 256) / 0.25, (x[ok] + 256) / 0.25], order=1)
    return best, float(np.sqrt(np.mean((zz[ok] - h0) ** 2))), int(ok.sum()), n


def main():
    world = open(f"{HOME_DIR}/terrain/lunar_south_pole.sdf").read()
    world = re.sub(r'    <model name="rocks_.*?</model>\n', "", world, flags=re.S)
    world = re.sub(r'    <plugin filename="lunar-gravity-system".*?</plugin>\n', "", world, flags=re.S)
    world = re.sub(r'    <plugin filename="gz-sim-link-attacher-system".*?</plugin>\n', "", world, flags=re.S)
    world = world.replace("  </world>", "".join(probe(i, x, y) for i, (x, y) in enumerate(POINTS)) + raster() + "\n  </world>")
    path = "/tmp/lunar_probe.sdf"
    open(path, "w").write(world)
    env = dict(os.environ, DISPLAY=":1",
               GZ_SIM_SYSTEM_PLUGIN_PATH="/usr/local/lib/lunar_south_pole",
               GZ_SIM_RESOURCE_PATH=f"{PX4}/Tools/simulation/gz/models")
    vgl = ["/opt/VirtualGL/bin/vglrun"] if os.path.exists("/opt/VirtualGL/bin/vglrun") else []
    sim = subprocess.Popen(vgl + ["gz", "sim", "-r", "-s", path], env=env,
                           stdout=open("/tmp/lunar_probe.log", "w"), stderr=subprocess.STDOUT)
    try:
        node = Node()
        poses, ranges = {}, {}

        def on_pose(msg):
            for p in msg.pose:
                poses[p.name] = p.position.z

        node.subscribe(Pose_V, "/world/lunar_south_pole/dynamic_pose/info", on_pose)
        for i in range(len(POINTS)):
            node.subscribe(LaserScan, f"/probe/{i}/scan", lambda m, i=i: ranges.__setitem__(i, m.ranges[0]))
        scans = []
        node.subscribe(LaserScan, "/probe/raster/scan", lambda m: scans.append(m) if not scans else None)
        t0 = time.time()
        while time.time() - t0 < 150 and len(ranges) < len(POINTS):
            time.sleep(0.5)
        time.sleep(25)       # let the bobs slide down and settle
        z = np.load(f"{HOME_DIR}/terrain/height.npy")
        print(f"{'point':>14} {'height.npy':>10} {'collision':>10} {'rendered':>10}")
        worst = 0.0
        for i, (x, y) in enumerate(POINTS):
            h = float(z[int(round((y + 256) / 0.25)), int(round((x + 256) / 0.25))])
            c = poses.get(f"bob_{i}")           # link pose, relative to its model at z = TOP
            r = ranges.get(i)
            col = None if c is None else TOP + c - 0.05
            vis = None if r is None or not np.isfinite(r) else TOP - r
            for v in (col, vis):
                if v is not None:
                    worst = max(worst, abs(v - h))
            fmt = lambda v: "      n/a" if v is None else f"{v:10.3f}"   # noqa: E731
            print(f"({x:5.0f},{y:5.0f}) {h:10.3f} {fmt(col)} {fmt(vis)}")
        print(f"worst disagreement {worst:.3f} m")
        if scans:
            (err, dx, dy), err0, count, _ = raster_shift(scans[0], z)
            print(f"rendered surface over {count} rays around ({RASTER['x']:.0f}, {RASTER['y']:.0f}): rms error "
                  f"{err0:.3f} m as placed; best fit is a shift of ({dx:+.3f}, {dy:+.3f}) m, rms {err:.3f} m")
    finally:
        sim.terminate()
        time.sleep(1)
        subprocess.run(["pkill", "-9", "-f", "gz sim -r -s /tmp/lunar_probe.sdf"], check=False)


if __name__ == "__main__":
    main()
