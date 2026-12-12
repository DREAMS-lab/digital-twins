"""ROS side of moving_checker.py --ros. Use the installed converter unchanged."""

import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from kestrel_event_camera.msg import EventArray
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, Image


def ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def start_binary(stack, work, package, name, *args):
    # Resolve executables in the caller's sourced ROS overlay. No ros2 daemon.
    binary = Path(get_package_prefix(package), "lib", package, name)
    with (work / f"{name}.log").open("w") as log:
        proc = subprocess.Popen([binary, *args], stdout=log, stderr=subprocess.STDOUT,
                                start_new_session=True, env={**os.environ, "ROS_LOG_DIR": str(work / "ros-log")})

    def stop():
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=4)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()

    stack.callback(stop)
    return proc


class PairedStreams:
    def __init__(self, stack, work, gz_rgb, gz_mono_info, frame_id=None):
        require(os.environ.get("GZ_PARTITION", "").startswith("evk4-smoke-")
                and os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST",
                "run the paired test only in its isolated checker environment")
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        stack.callback(rclpy.shutdown)
        self.node = rclpy.create_node("kestrel_paired_checker")
        stack.callback(self.node.destroy_node)
        self.events, self.frames = [], []
        self.rgb_info_stamps, self.mono_info_stamps = set(), set()
        self.calibrations = {}
        self.node.create_subscription(EventArray, "/kestrel/camera/events", self.event, qos_profile_sensor_data)
        self.node.create_subscription(Image, "/kestrel/camera/image", self.image, 5)
        self.node.create_subscription(CameraInfo, "/kestrel/camera/camera_info", lambda m: self.info("rgb", m), 5)
        self.node.create_subscription(CameraInfo, gz_mono_info, lambda m: self.info("mono", m), 5)
        self.bridge = start_binary(
            stack, work, "ros_gz_bridge", "parameter_bridge",
            gz_rgb + "/image@sensor_msgs/msg/Image[gz.msgs.Image",
            gz_rgb + "/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            gz_mono_info + "@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            "--ros-args", "-r", gz_rgb + "/image:=/kestrel/camera/image",
            "-r", gz_rgb + "/camera_info:=/kestrel/camera/camera_info")
        # Test the deployed default unchanged unless using another stock camera
        # that explicitly declares a different optical frame in its SDF.
        self.expected_frame = frame_id or "x500_gimbal_0/camera_link/camera"
        args = ["--ros-args", "-p", "frame_id:=" + frame_id] if frame_id else []
        self.converter = start_binary(stack, work, "kestrel_event_camera", "event_camera_node", *args)

    def spin(self, timeout):
        require(self.bridge.poll() is None and self.converter.poll() is None,
                "a ROS process exited; see parameter_bridge.log and event_camera_node.log")
        rclpy.spin_once(self.node, timeout_sec=timeout)

    def ready(self):
        return len(self.events) >= 2 and len(self.frames) >= 2 and len(self.calibrations) == 2

    def image(self, msg):
        require((msg.width, msg.height, msg.encoding) == (1280, 720, "rgb8")
                and msg.step >= 3 * msg.width and len(msg.data) == msg.step * msg.height,
                "invalid reference RGB image")
        self.frames.append((ns(msg.header.stamp), time.monotonic(), msg.header.frame_id))

    def info(self, key, msg):
        require((msg.width, msg.height) == (1280, 720) and msg.k[0] > 0 and msg.k[4] > 0,
                "missing or invalid camera calibration")
        self.calibrations[key] = (msg.header.frame_id, msg.distortion_model, tuple(msg.k),
                                  tuple(msg.d), tuple(msg.r), tuple(msg.p))
        stamps = self.rgb_info_stamps if key == "rgb" else self.mono_info_stamps
        stamps.add(ns(msg.header.stamp))

    def event(self, msg):
        start, end = ns(msg.header.stamp), ns(msg.end_stamp)
        x, y, p, dt = map(np.asarray, (msg.x, msg.y, msg.polarity, msg.dt_ns))
        require((msg.width, msg.height) == (1280, 720) and end >= start
                and len(x) == len(y) == len(p) == len(dt), "invalid event packet layout or interval")
        require(not msg.reset or (start == end and len(x) == 0), "invalid reset packet")
        if len(x):
            require(x.max() < msg.width and y.max() < msg.height and p.max() <= 1
                    and int(dt[-1]) <= end - start and np.all(dt[1:] >= dt[:-1]),
                    "event pixel, polarity or interpolated time outside interval")
        self.events.append((end, time.monotonic(), msg.header.frame_id, len(x), int(p.sum()),
                            int(msg.truncated), msg.sample_index))

    def report(self, start, end, gz_rgb, gz_mono):
        def summarize(rows, source):
            require(len(rows) >= 2, "fewer than two ROS samples in measured window")
            require(all(a[0] < b[0] for a, b in zip(rows, rows[1:])), "non-monotone ROS sim time")
            gz_stamps = {s for s, _ in source}
            lo, hi = min(gz_stamps), max(gz_stamps)
            # A ROS callback at either window boundary can arrive before our
            # independent Gazebo observer. Every stamp in the shared span must
            # match exactly; wall-clock stamps or invented samples don't pass.
            in_span = {r[0] for r in rows if lo <= r[0] <= hi}
            matches = len(in_span & gz_stamps)
            require(matches >= 2 and matches == len(in_span),
                    f"could verify only {matches}/{len(in_span)} ROS sim stamps in the shared span")
            return {"samples": len(rows), "first_sim_ns": rows[0][0], "last_sim_ns": rows[-1][0],
                    "hz_sim": (len(rows)-1)*1e9/(rows[-1][0]-rows[0][0]),
                    "hz_wall": (len(rows)-1)/(rows[-1][1]-rows[0][1]), "matching_gz_stamps": matches,
                    "outside_gz_observation_span": len(rows)-len(in_span)}

        rgb = [r for r in self.frames if start <= r[1] <= end]
        events = [r for r in self.events if start <= r[1] <= end]
        rgb_stats, event_stats = summarize(rgb, gz_rgb), summarize(events, gz_mono)
        rgb_cal, mono_cal = self.calibrations["rgb"], self.calibrations["mono"]
        require(rgb_cal[1:] == mono_cal[1:], "RGB and render CameraInfo calibrations differ")
        require(any(r[0] in self.rgb_info_stamps for r in rgb)
                and any(r[0] in self.mono_info_stamps for r in events), "no time-matched CameraInfo")
        frames = {r[2] for r in rgb + events} | {rgb_cal[0]}
        require(frames == {self.expected_frame},
                f"RGB, CameraInfo and default event frames must agree, got {sorted(frames)}; "
                "use the gimbal SDF installed for Kestrel")
        count, on, truncated = (sum(r[i] for r in events) for i in (3, 4, 5))
        require(0 < on < count and truncated == 0, "missing event polarity or truncated checker packets")
        require(event_stats["hz_sim"] > rgb_stats["hz_sim"], "no high-rate decoded stream")
        indices = [r[6] for r in events]
        require(all(a < b for a, b in zip(indices, indices[1:])), "non-monotone event sample index")
        return {"rgb": rgb_stats, "events": event_stats, "on": on, "off": count-on, "truncated": truncated,
                "missed_sample_indices": indices[-1]-indices[0]+1-len(indices),
                "reference_frame_id": rgb_cal[0], "render_info_frame_id": mono_cal[0], "K": rgb_cal[2]}
