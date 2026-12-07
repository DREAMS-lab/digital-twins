#!/usr/bin/env python3
"""Render cost per sensor: CPU ms of the busiest gz-server threads per sim second while a set of sensor topics is subscribed."""
import os, signal, subprocess, sys, time, re
render = None
os.environ.setdefault("GZ_PARTITION", "lunar_south_pole")
W = "/world/lunar_south_pole"
R = W + "/model/lunar_rover_0/link"; H = W + "/model/moonfall_hopper_1/link"
T = {"stereo_left": R + "/stereo_left_link/sensor/stereo_left/image",
     "stereo_right": R + "/stereo_right_link/sensor/stereo_right/image",
     "lidar": R + "/velodyne_link/sensor/velodyne/scan/points",
     "front": R + "/front_camera_link/sensor/camera/image",
     "down": H + "/down_camera_link/sensor/down_camera/image",
     "fwd": H + "/fwd_camera_link/sensor/fwd_camera/image"}
pid = int(subprocess.check_output(["pgrep", "-f", "gz sim --verbose=1 -r -s"]).split()[0])
tick = os.sysconf("SC_CLK_TCK")
def threads():
    out = {}
    for t in os.listdir(f"/proc/{pid}/task"):
        try:
            f = open(f"/proc/{pid}/task/{t}/stat").read().rsplit(")", 1)[1].split()
            out[int(t)] = (int(f[11]) + int(f[12])) / tick
        except OSError: pass
    return out
def simtime():
    o = subprocess.run(["gz", "topic", "-e", "-t", "/stats", "-n", "1"], capture_output=True, text=True, timeout=10).stdout
    m = re.search(r"sim_time \{\s*(?:sec: (\d+))?\s*(?:nsec: (\d+))?", o)
    return int(m.group(1) or 0) + int(m.group(2) or 0) * 1e-9
def measure(names, window=12.0):
    subs = [subprocess.Popen(["gz", "topic", "-e", "-t", T[n]], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) for n in names]
    time.sleep(4)
    a, s0, w0 = threads(), simtime(), time.time()
    time.sleep(window)
    b, s1, w1 = threads(), simtime(), time.time()
    for p in subs: p.send_signal(signal.SIGINT)
    for p in subs: p.wait()
    ds = s1 - s0
    d = {t: 1000 * (b[t] - a.get(t, 0)) / ds for t in b}
    global render
    if render is None:
        render = max((t for t in d if t != pid), key=lambda t: d[t])
    rest = sum(c for t, c in d.items() if t not in (pid, render))
    print(f"{'+'.join(names) or 'none':46s} RTF {ds/(w1-w0):5.3f}   cpu ms per sim s: sim {d[pid]:4.0f}  render {d.get(render, 0):4.0f}  workers {rest:5.0f}", flush=True)
    time.sleep(3)
sets = [s.split("+") if s != "none" else [] for s in (sys.argv[1:] or ["stereo_left+stereo_right+lidar+front+down+fwd", "none", "stereo_left", "stereo_left+stereo_right", "lidar", "front", "down", "fwd", "stereo_left+stereo_right+lidar", "stereo_left+stereo_right+lidar+front+down+fwd"])]
for s in sets: measure(s)
