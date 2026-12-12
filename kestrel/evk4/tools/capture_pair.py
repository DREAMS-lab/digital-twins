#!/usr/bin/env python3
"""Save two successive ROS RGB images and their decoded events, in simulation time.

Source the Jazzy event-package overlay and select the camera's ROS domain first.
For moving_checker.py --ros, also source the private run directory's env.sh.
Then run (no Gazebo Python bindings, cv_bridge or Metavision required):

  python3 capture_pair.py /path/to/NEW/sample --timeout 30

The output directory must not exist (parents are created as needed). No files
are written until a pair passes validation. rgb0.png and rgb1.png are lossless
RGB frames, not renderings of events. events.npz contains t_ns (absolute int64
simulation nanoseconds), x/y (uint16), polarity (uint8: 1 ON, 0 OFF), frame_id,
frame_shape (H,W,3), rgb_stamps_ns, rgb_publication_sequence, and the contributing
event_packet_indices / event_intervals_ns. Load with np.load(..., allow_pickle=False).
The selected interval is (rgb_stamps_ns[0], rgb_stamps_ns[1]], including rounded
zero-offset events from a packet that starts exactly at the second RGB stamp.

Both subscriptions use best-effort sensor QoS. The RGB writer sequence must be
available from the RMW (e.g. Jazzy Fast DDS); a gap is never silently treated as
an adjacent pair. One publisher per topic is expected. Event packet indices and
timestamps certify continuity at the converter output, not completeness upstream
of either publisher. A stationary interval legitimately has zero events. Use
--require-both-polarities only when trying to capture motion for an example.
"""

import argparse
from collections import deque
from dataclasses import dataclass
import math
import os
from pathlib import Path
import sys
import time

import numpy as np
from PIL import Image


def ns(stamp):
    if not (stamp.sec >= 0 and 0 <= stamp.nanosec < 1_000_000_000):
        raise ValueError("invalid simulation stamp")
    return stamp.sec * 1_000_000_000 + stamp.nanosec


@dataclass
class Frame:
    stamp: int
    seq: int
    key: tuple  # (frame_id, height, width)
    rgb: np.ndarray


@dataclass
class Packet:
    start: int
    end: int
    index: int
    key: tuple
    x: np.ndarray
    y: np.ndarray
    polarity: np.ndarray
    dt: np.ndarray


class Matcher:
    # Bounded even if one topic disappears, timestamps freeze or only heartbeats arrive.
    MAX_IMAGE_BYTES = 16 * 1024 * 1024
    MAX_EVENTS = 2_000_000
    MAX_PACKETS = 128

    def __init__(self, require_both=False):
        self.frames = deque(maxlen=6)
        self.packets = deque()
        self.count = 0
        self.require_both = require_both
        self.seen_rgb = self.seen_events = 0
        self.last_reason = "waiting for both topics"

    def clear(self, reason):
        self.frames.clear()
        self.packets.clear()
        self.count = 0
        self.last_reason = reason

    def image(self, msg, info):
        self.seen_rgb += 1
        seq = info.get("publication_sequence_number")
        if seq is None or seq < 0:
            raise RuntimeError("RGB writer sequence unavailable: cannot certify consecutive frames")
        w, h = msg.width, msg.height
        key = (msg.header.frame_id, h, w)
        if (not key[0] or not w or not h or msg.encoding not in ("rgb8", "bgr8")
                or msg.step < w * 3 or len(msg.data) != msg.step * h
                or len(msg.data) > self.MAX_IMAGE_BYTES):
            self.clear("invalid or oversized RGB image (expected rgb8/bgr8)")
            return
        stamp = ns(msg.header.stamp)
        if self.frames:
            prev = self.frames[-1]
            if stamp <= prev.stamp or seq <= prev.seq or key != prev.key:
                self.clear("RGB clock, publisher sequence or geometry restarted")
            elif seq != prev.seq + 1:
                self.frames.clear()
                self.last_reason = "nonconsecutive RGB publication sequences"
        rows = np.frombuffer(msg.data, np.uint8).reshape(h, msg.step)
        pixels = rows[:, :3*w].reshape(h, w, 3)
        if msg.encoding == "bgr8":
            pixels = pixels[:, :, ::-1]
        self.frames.append(Frame(stamp, seq, key, pixels))

    def event(self, msg):
        self.seen_events += 1
        if msg.truncated or msg.reset:
            self.clear("event interval truncated or reference reset")
            return
        start, end = ns(msg.header.stamp), ns(msg.end_stamp)
        key = (msg.header.frame_id, msg.height, msg.width)
        n = len(msg.x)
        if (not all(key) or end < start or not msg.sample_index or n > self.MAX_EVENTS
                or not n == len(msg.y) == len(msg.polarity) == len(msg.dt_ns)):
            self.clear("invalid or oversized event packet")
            return
        x, y, p, dt = map(np.asarray, (msg.x, msg.y, msg.polarity, msg.dt_ns))
        if n and (end == start or int(x.max()) >= key[2] or int(y.max()) >= key[1]
                  or int(p.max()) > 1 or int(dt[-1]) > end - start or (dt[1:] < dt[:-1]).any()):
            self.clear("event coordinate, polarity or time outside packet")
            return
        if self.packets:
            prev = self.packets[-1]
            if start != prev.end or msg.sample_index != prev.index + 1 or key != prev.key:
                self.clear("noncontiguous event timestamps, indices or geometry")
        self.packets.append(Packet(start, end, msg.sample_index, key, x, y, p, dt))
        self.count += n
        while len(self.packets) > self.MAX_PACKETS or self.count > self.MAX_EVENTS:
            self.count -= len(self.packets.popleft().x)

    def take(self):
        while self.packets and len(self.frames) >= 2:
            a, b = self.frames[0], self.frames[1]
            if a.key != self.packets[0].key or a.stamp < self.packets[0].start:
                self.frames.popleft()
                self.last_reason = "RGB start not covered by matching event packets"
                continue
            if self.packets[-1].end <= b.stamp:
                break  # Need a watermark strictly AFTER b, even if a packet ends at b.
            self.frames.popleft()
            parts = [s for s in self.packets if s.end > a.stamp and s.start <= b.stamp]
            if not parts:
                continue
            columns = {name: [] for name in ("t_ns", "x", "y", "polarity")}
            for s in parts:
                lo, hi = s.dt.searchsorted([a.stamp - s.start, b.stamp - s.start], side="right")
                columns["t_ns"].append(s.start + s.dt[lo:hi].astype(np.int64))
                for name in ("x", "y", "polarity"):
                    columns[name].append(getattr(s, name)[lo:hi])
            arrays = {name: np.concatenate(slices) for name, slices in columns.items()}
            if self.require_both and not (0 < int(arrays["polarity"].sum()) < len(arrays["x"])):
                self.last_reason = "covered interval did not contain both polarities"
                continue
            arrays.update(frame_shape=np.asarray(a.rgb.shape, np.int32), frame_id=np.asarray(a.key[0]),
                          rgb_stamps_ns=np.array([a.stamp, b.stamp], np.int64),
                          rgb_publication_sequence=np.array([a.seq, b.seq], np.uint64),
                          event_packet_indices=np.array([s.index for s in parts], np.uint64),
                          event_intervals_ns=np.array([(s.start, s.end) for s in parts], np.int64))
            return a, b, arrays
        return None


def write_pair(path, a, b, arrays):
    # mkdir is the final no-overwrite check even if another capture won the race.
    path.mkdir(parents=True, exist_ok=False)
    created = []
    try:
        for name, image in (("rgb0.png", a.rgb), ("rgb1.png", b.rgb), ("events.npz", None)):
            file = path / name
            with file.open("xb") as stream:
                created.append(file)
                if image is None:
                    np.savez_compressed(stream, **arrays)
                else:
                    Image.fromarray(image).save(stream, format="PNG")
    except BaseException:
        for file in created:
            file.unlink(missing_ok=True)
        path.rmdir()
        raise


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("output", type=Path, help="new sample directory")
    parser.add_argument("--rgb-topic", default="/kestrel/camera/image")
    parser.add_argument("--events-topic", default="/kestrel/camera/events")
    parser.add_argument("--timeout", type=float, default=30, help="wall seconds (default: 30)")
    parser.add_argument("--require-both-polarities", action="store_true")
    args = parser.parse_args(argv)
    if os.path.lexists(args.output):
        parser.error(f"output already exists: {args.output}")
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout must be positive and finite")

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image as RosImage
    from kestrel_event_camera.msg import EventArray

    matcher = Matcher(args.require_both_polarities)
    rclpy.init(args=[])
    node = rclpy.create_node(f"kestrel_capture_pair_{os.getpid()}")
    try:
        rgb = node.create_subscription(RosImage, args.rgb_topic, matcher.image, qos_profile_sensor_data)
        ev = node.create_subscription(EventArray, args.events_topic, matcher.event, qos_profile_sensor_data)
        deadline = time.monotonic() + args.timeout
        while rclpy.ok() and time.monotonic() < deadline:
            if rgb.get_publisher_count() > 1 or ev.get_publisher_count() > 1:
                raise RuntimeError("multiple publishers on the same input topic; isolate one camera pair")
            rclpy.spin_once(node, timeout_sec=max(0, min(.25, deadline - time.monotonic())))
            pair = matcher.take()
            if pair:
                write_pair(args.output, *pair)
                a, b, arrays = pair
                on = int(arrays["polarity"].sum())
                print(f"{args.output}: ({a.stamp}, {b.stamp}] ns; {len(arrays['x'])} events "
                      f"({on} ON / {len(arrays['x']) - on} OFF)")
                return 0
        raise RuntimeError(f"no complete pair: {matcher.seen_rgb} RGB / {matcher.seen_events} event "
                           f"messages; {matcher.last_reason}")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, RuntimeError, ValueError) as exc:
        sys.exit(f"capture_pair: {exc}")
