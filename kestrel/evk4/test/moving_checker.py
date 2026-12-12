#!/usr/bin/env python3
"""Headless Harmonic smoke: render a rotating checker using the complete profiled gimbal.

Run with the system Python (gz.transport13, gz.msgs10, psutil) in a Jazzy +
Gazebo Harmonic environment:
  python3 moving_checker.py /path/to/stock/gimbal --seconds 12

Full Kestrel camera + ROS check (source the built event package setup first):
  python3 moving_checker.py "$KESTREL_GIMBAL" --full-models "$PX4_MODELS" \\
      --ros --domain-id "$TEST_DOMAIN" --seconds 12

KESTREL_GIMBAL is the installed gimbal resource directory; PX4_MODELS is the
PX4 Tools/simulation/gz/models directory. TEST_DOMAIN is an unused local ROS
domain. --full-models includes the actual model://x500_gimbal with instance
name x500_gimbal_0; --ros starts only the reference bridges and the installed
event node with default parameters. No PX4 or vehicle commands. The vehicle
is fixed in place and the checker moves. Every run creates a private Gazebo
partition; its env.sh, logs and measured result.json are in the printed dir.
"""

import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
import shlex
import signal
import statistics
import subprocess
import sys
import tempfile
import time
import uuid
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from gimbal_profile import INFO_TOPIC, TOPIC, generate


WORLD = "evk4_checker"


def checker_world(full, instance):
    # Rotate a checkerboard about its centre in the y-z plane, 2 m from
    # the lens. Bright and dark squares create both polarities continuously.
    squares = []
    for row in range(6):
        for col in range(8):
            v = "0.95" if (col + row) % 2 else "0.035"
            squares.append(f"""<visual name="r{row}c{col}">
              <pose>0 {(col-3.5)*.24} {(row-2.5)*.24} 0 0 0</pose>
              <geometry><box><size>0.04 0.24 0.24</size></box></geometry>
              <material><ambient>{v} {v} {v} 1</ambient>
              <diffuse>{v} {v} {v} 1</diffuse></material></visual>""")
    return f"""<sdf version="1.9"><world name="{WORLD}">
      <physics name="default" type="ignored"><max_step_size>0.001666667</max_step_size>
        <real_time_factor>1</real_time_factor></physics>
      <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
      <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
        <render_engine>ogre2</render_engine></plugin>
      <scene><ambient>1 1 1 1</ambient><background>.15 .15 .15 1</background></scene>
      <include><uri>model://{'x500_gimbal' if full else 'gimbal'}</uri><name>{instance}</name>
        <static>true</static><pose>0 0 1 0 0 {0 if full else 3.14159265}</pose></include>
      <model name="turntable"><pose>2 0 {1.10 if full else .84} 0 0 0</pose>
        <link name="rotor">{''.join(squares)}</link>
        <joint type="revolute" name="axle"><parent>world</parent><child>rotor</child>
          <axis><xyz>1 0 0</xyz></axis></joint>
        <plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">
          <joint_name>axle</joint_name><initial_velocity>1</initial_velocity></plugin>
      </model></world></sdf>"""


class Stream:
    def __init__(self, pixel_format):
        self.format = pixel_format
        self.samples = []
        self.invalid = self.changes = 0
        self.last = None

    def receive(self, msg):
        t = msg.header.stamp
        wall = time.monotonic()
        if (msg.width, msg.height, msg.pixel_format_type) != (1280, 720, self.format):
            self.invalid += 1
        # Tiny spatial sample for a scene-motion check; don't save full images.
        if len(self.samples) % 7 == 0:
            sample = msg.data[::1231]
            self.changes += self.last is not None and self.last != sample
            self.last = sample
        self.samples.append((t.sec * 1_000_000_000 + t.nsec, wall))

    def report(self, start, end):
        samples = [(s, w) for s, w in self.samples if start <= w <= end]
        if len(samples) < 2:
            raise RuntimeError(f"received only {len(samples)} frames")
        sim, wall = zip(*samples)
        dt = [(b-a)/1e6 for a, b in zip(sim, sim[1:])]
        span = (sim[-1]-sim[0])/1e9
        if min(dt) <= 0 or self.invalid or not self.changes:
            raise RuntimeError(f"bad frames: min dt={min(dt)}, invalid={self.invalid}, changes={self.changes}")
        return {"frames": len(sim), "first_sim_ns": sim[0], "last_sim_ns": sim[-1],
                "hz_sim": (len(sim)-1)/span, "hz_wall": (len(sim)-1)/(wall[-1]-wall[0]),
                "rtf": span/(wall[-1]-wall[0]), "interval_ms_median": statistics.median(dt),
                "interval_ms_max": max(dt), "changed_samples_including_warmup": self.changes}


def cpu_seconds(process):
    import psutil
    tree = psutil.Process(process.pid)
    clocks = [p.cpu_times() for p in [tree, *tree.children(recursive=True)]]
    return sum(c.user + c.system for c in clocks)


def main():
    def terminate(_signal, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, terminate)
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("gimbal", type=Path, help="stock PX4 gimbal resource directory (SDF, config, meshes)")
    ap.add_argument("--seconds", type=float, default=12)
    ap.add_argument("--domain-id", type=int, help="unused local ROS domain (required with --ros)")
    ap.add_argument("--run-dir", type=Path, help="new directory for env.sh, logs, result.json")
    ap.add_argument("--rgb-only", action="store_true", help="control run with the unmodified stock SDF")
    ap.add_argument("--full-models", type=Path, help="PX4 Gazebo models directory; include the full x500_gimbal")
    ap.add_argument("--ros", action="store_true", help="also verify reference RGB, calibration and default events")
    args = ap.parse_args()
    if args.ros and (args.rgb_only or not args.full_models or args.domain_id is None):
        ap.error("--ros requires --full-models, an explicit unused --domain-id, and both cameras")
    if args.domain_id is None:
        args.domain_id = 1 + uuid.uuid4().int % 100  # no ROS participants in renderer-only mode
    if not (0 < args.seconds <= 3600 and 0 <= args.domain_id <= 101):
        ap.error("use a duration in (0, 3600] seconds and a local ROS domain in 0..101")
    if args.run_dir is None:
        work = Path(tempfile.mkdtemp(prefix="evk4-checker-"))
    else:
        work = args.run_dir.resolve()
        work.mkdir(mode=0o700)  # refuses to overwrite an earlier run
    overlay = work / "models/gimbal"
    src = args.gimbal.resolve(strict=True)
    if args.rgb_only:
        overlay.mkdir(parents=True)
        (overlay / "model.sdf").symlink_to(src / "model.sdf")
    else:
        generate(src / "model.sdf", overlay / "model.sdf")
    for asset in src.iterdir():
        if asset.name != "model.sdf":
            (overlay / asset.name).symlink_to(asset)
    roots = [str(overlay.parent)]
    if args.full_models:
        models = args.full_models.resolve(strict=True)
        for resource in ("x500_gimbal", "x500", "x500_base"):
            if not (models / resource / "model.sdf").is_file():
                ap.error(f"missing {resource}/model.sdf under --full-models")
        # Preserve the stock include graph: x500_gimbal merges x500 and gimbal,
        # x500 merges x500_base. Only model://gimbal resolves to the private copy.
        roots.append(str(models))
    instance = "x500_gimbal_0" if args.full_models else "rig"
    rgb_base = f"/world/{WORLD}/model/{instance}/link/camera_link/sensor/camera"
    rgb = rgb_base + "/image"
    world = work / "checker.sdf"
    world.write_text(checker_world(args.full_models is not None, instance))
    env = {"GZ_PARTITION": "evk4-smoke-" + uuid.uuid4().hex,
           "GZ_IP": "127.0.0.1", "ROS_DOMAIN_ID": str(args.domain_id),
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST", "GZ_SIM_RESOURCE_PATH": os.pathsep.join(roots)}
    unset = ("GZ_RELAY", "ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER", "ROS_LOCALHOST_ONLY",
             "FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE", "CYCLONEDDS_URI")
    for key in unset:
        os.environ.pop(key, None)
    os.environ.update(env)  # before importing transport (discovery is process-wide)
    (work / "env.sh").write_text("unset " + " ".join(unset) + "\n" +
                                 "".join(f"export {k}={shlex.quote(v)}\n" for k, v in env.items()))
    print(f"Scratch: {work}\nConsumers: source {work}/env.sh\nRGB: {rgb}\n"
          f"Mono: {'disabled' if args.rgb_only else TOPIC}", flush=True)

    from gz.msgs10.image_pb2 import Image
    from gz.transport13 import Node
    formats = Image.DESCRIPTOR.fields_by_name["pixel_format_type"].enum_type.values_by_name
    node = Node()
    streams = {rgb: Stream(formats["RGB_INT8"].number)}
    if not args.rgb_only:
        streams[TOPIC] = Stream(formats["L_INT8"].number)
    for topic, stream in streams.items():
        node.subscribe(Image, topic, stream.receive)
    # Leave only our own renderer process group to clean up. Private HOME keeps
    # OGRE's renderer log (including GPU identity) with the measurements.
    with (work / "gazebo.log").open("w") as log, ExitStack() as stack:
        paired = None
        if args.ros:
            from paired_streams import PairedStreams
            rgb_sensor = ET.parse(src / "model.sdf").find("./model/link[@name='camera_link']/sensor[@name='camera']")
            frame = (rgb_sensor.findtext("gz_frame_id") or "").strip()
            paired = PairedStreams(stack, work, rgb_base, INFO_TOPIC, frame or None)
        spin_or_wait = paired.spin if paired else time.sleep
        sim = subprocess.Popen(["gz", "sim", "-s", "-r", "-v", "3", "--headless-rendering", str(world)],
                               stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                               env={**os.environ, "GZ_HOMEDIR": str(work), "HOME": str(work)})
        try:
            deadline = time.monotonic() + 30
            while min(len(s.samples) for s in streams.values()) < 4 or (paired and not paired.ready()):
                if sim.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError(f"did not receive all requested streams; see logs in {work}")
                spin_or_wait(.1)
            warm_end = time.monotonic() + 1
            while time.monotonic() < warm_end:
                spin_or_wait(.05)
            cpu0, start = cpu_seconds(sim), time.monotonic()
            if paired:
                while time.monotonic() < start + args.seconds:
                    paired.spin(.05)
            else:
                time.sleep(args.seconds)
            end, cpu1 = time.monotonic(), cpu_seconds(sim)
            result = {"instance": instance, "gazebo_cpu_cores": (cpu1-cpu0)/(end-start), "wall_s": end-start,
                      "streams": {topic: s.report(start, end) for topic, s in streams.items()}}
            if paired:
                result["ros"] = paired.report(start, end, streams[rgb].samples, streams[TOPIC].samples)
            (work / "result.json").write_text(json.dumps(result, indent=2) + "\n")
            print(json.dumps(result, indent=2))
            if not args.rgb_only and result["streams"][TOPIC]["hz_sim"] <= result["streams"][rgb]["hz_sim"]:
                raise RuntimeError("mono subscriber did not receive a higher simulated rate than RGB")
        finally:
            if sim.poll() is None:
                os.killpg(sim.pid, signal.SIGINT)
                try:
                    sim.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(sim.pid, signal.SIGKILL)
                    sim.wait()
            for topic in streams:
                node.unsubscribe(topic)


if __name__ == "__main__":
    main()
