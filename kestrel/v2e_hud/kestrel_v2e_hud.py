#!/usr/bin/env python3
"""v2e event emulation on Kestrel's gimbal camera, with a debug HUD.

Subscribes to /kestrel/camera/image (the gimbal RGB camera bridged from Gazebo),
converts each frame to luma and feeds it to v2e's EventEmulator (DVS pixel
model: log intensity, per-pixel ON/OFF thresholds with mismatch, leak). Frame
time is the image header stamp (simulation time), so the emulator sees sim
time even when the real-time factor is below 1. No SuperSloMo frame
interpolation is used, so events within one frame interval get linearly
interpolated timestamps (same as v2e --disable_slomo).

Publishes /kestrel/hud/event_debug_image (rgb8, 5 Hz):
  [ intensity (luma fed to v2e) | event-integrated image | state panel ]
The panel shows drone roll / pitch / heading and gimbal roll / pitch / yaw
(measured joint angles plus the last command), from Gazebo ground truth.

Run inside digital-twin-locutus with run_kestrel_v2e_hud.sh (it sets the
private v2e/torch library path). --sample PATH writes one HUD PNG and exits.
"""
import argparse
import math
import os
import threading
import time

os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")

import cv2
import numpy as np

W_PANE, H_PANE = 640, 360
PANEL_W = 330

# Colors are RGB (the output image is rgb8).
WHITE = (235, 235, 235)
YELLOW = (255, 214, 70)
CYAN = (70, 220, 255)
GREEN = (90, 230, 130)
RED = (255, 90, 80)
BLUE = (80, 150, 255)
GREY = (150, 150, 158)
DIM = (18, 20, 24)
ON_RGB = np.array([255, 70, 60], np.float32)
OFF_RGB = np.array([60, 140, 255], np.float32)


# ---------- quaternion helpers (w, x, y, z) ----------
def qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    )


def qconj(q):
    return (q[0], -q[1], -q[2], -q[3])


def joint_angle(q_parent, q_child, axis):
    """Angle of a single-axis revolute joint from the two link orientations."""
    w, x, y, z = qmul(qconj(q_parent), q_child)
    s = x * axis[0] + y * axis[1] + z * axis[2]
    a = 2.0 * math.atan2(s, w)
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def enu_flu_to_ned_frd(q):
    """Gazebo model quaternion (ENU world, FLU body) -> roll, pitch, heading (deg)."""
    w, x, y, z = q
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    # FLU->FRD: roll unchanged, pitch sign flips; ENU yaw (CCW from east) -> heading (CW from north).
    heading = (90.0 - math.degrees(yaw)) % 360.0
    return math.degrees(roll), -math.degrees(pitch), heading


# ---------- drawing ----------
def put(img, xy, text, color=WHITE, scale=0.5, thick=1):
    x, y = xy
    cv2.putText(img, text, (x + 1, y + 1), cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), thick + 1, cv2.LINE_AA)
    cv2.putText(img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv2.LINE_AA)


def fmt(v, unit="deg", digits=1, width=7):
    if v is None or not math.isfinite(v):
        return "     --"
    return f"{v:+{width}.{digits}f} {unit}"


def event_image(ev, h, w):
    """Integrate events [t,x,y,p] into an RGB image: ON red, OFF blue, on dark grey."""
    out = np.full((h, w, 3), 28.0, np.float32)
    if ev is None or len(ev) == 0:
        return out.astype(np.uint8)
    x = ev[:, 1].astype(np.int64)
    y = ev[:, 2].astype(np.int64)
    p = ev[:, 3]
    ok = (x >= 0) & (x < w) & (y >= 0) & (y < h)
    x, y, p = x[ok], y[ok], p[ok]
    on = np.zeros((h, w), np.float32)
    off = np.zeros((h, w), np.float32)
    np.add.at(on, (y[p > 0], x[p > 0]), 1.0)
    np.add.at(off, (y[p < 0], x[p < 0]), 1.0)
    # 1 event -> half intensity, 3+ -> full.
    a_on = np.clip(on / 3.0 + (on > 0) * 0.35, 0, 1)[..., None]
    a_off = np.clip(off / 3.0 + (off > 0) * 0.35, 0, 1)[..., None]
    out = out * (1 - a_on) + ON_RGB * a_on
    out = out * (1 - a_off) + OFF_RGB * a_off
    return np.clip(out, 0, 255).astype(np.uint8)


def gimbal_icon(img, cx, cy, r, pitch_deg, yaw_deg):
    """Side view (pitch) and top view (yaw) of the camera boresight."""
    cv2.circle(img, (cx, cy), r, (70, 74, 82), 1, cv2.LINE_AA)
    cv2.line(img, (cx - r, cy), (cx + r, cy), (70, 74, 82), 1)
    if pitch_deg is not None:
        a = math.radians(pitch_deg)
        cv2.arrowedLine(img, (cx, cy), (int(cx + r * math.cos(a)), int(cy - r * math.sin(a))), YELLOW, 2, cv2.LINE_AA, tipLength=0.25)
    put(img, (cx - r, cy + r + 14), "pitch (side)", GREY, 0.38)
    cx2 = cx + 2 * r + 30
    cv2.circle(img, (cx2, cy), r, (70, 74, 82), 1, cv2.LINE_AA)
    cv2.line(img, (cx2, cy + r), (cx2, cy - r), (70, 74, 82), 1)
    if yaw_deg is not None:
        a = math.radians(yaw_deg)
        cv2.arrowedLine(img, (cx2, cy), (int(cx2 + r * math.sin(a)), int(cy - r * math.cos(a))), CYAN, 2, cv2.LINE_AA, tipLength=0.25)
    put(img, (cx2 - r, cy + r + 14), "yaw (top)", GREY, 0.38)


def render(luma, ev, s):
    """luma: HxW uint8 or None; ev: [N,4] events for the shown window; s: state dict."""
    if luma is None:
        inten = np.full((H_PANE, W_PANE, 3), 14, np.uint8)
        put(inten, (190, 185), "waiting for camera", YELLOW, 0.7, 2)
        evi = np.full((H_PANE, W_PANE, 3), 28, np.uint8)
    else:
        h, w = luma.shape
        inten = cv2.resize(cv2.cvtColor(luma, cv2.COLOR_GRAY2RGB), (W_PANE, H_PANE), interpolation=cv2.INTER_AREA)
        evi = cv2.resize(event_image(ev, h, w), (W_PANE, H_PANE), interpolation=cv2.INTER_AREA)
    for img in (inten, evi):
        cx, cy = W_PANE // 2, H_PANE // 2
        for d in ((-24, 0, -8, 0), (8, 0, 24, 0), (0, -24, 0, -8), (0, 8, 0, 24)):
            cv2.line(img, (cx + d[0], cy + d[1]), (cx + d[2], cy + d[3]), YELLOW, 1, cv2.LINE_AA)
    put(inten, (8, 20), "INTENSITY (luma -> v2e)", WHITE, 0.55, 1)
    put(evi, (8, 20), f"EVENTS (integrated)  {s.get('win_ms', 0):.0f} ms sim", WHITE, 0.55, 1)
    n_on, n_off = s.get("n_on", 0), s.get("n_off", 0)
    put(evi, (8, H_PANE - 12), f"ON {n_on}", tuple(int(c) for c in ON_RGB), 0.55, 1)
    put(evi, (200, H_PANE - 12), f"OFF {n_off}", tuple(int(c) for c in OFF_RGB), 0.55, 1)

    panel = np.full((H_PANE, PANEL_W, 3), DIM, np.uint8)
    y = 22

    def line(text, color=WHITE, scale=0.47, step=19):
        nonlocal y
        put(panel, (10, y), text, color, scale)
        y += step

    line("KESTREL  x500_gimbal_0  (gz truth)", YELLOW, 0.47, 22)
    line(f"roll     {fmt(s.get('roll'))}")
    line(f"pitch    {fmt(s.get('pitch'))}")
    hd = s.get("heading")
    line(f"heading  {'     --' if hd is None else f'{hd:7.1f} deg'}")
    alt = s.get("alt")
    line(f"alt      {'     --' if alt is None else f'{alt:+7.2f} m'}", GREY)
    y += 4
    line("GIMBAL  meas          cmd", YELLOW, 0.47, 21)
    for k in ("g_roll", "g_pitch", "g_yaw"):
        c = s.get(k + "_cmd")
        cs = "   --" if c is None else f"{c:+6.1f}"
        line(f"{k[2:]:6} {fmt(s.get(k))}   {cs}")
    gimbal_icon(panel, 45, y + 24, 24, s.get("g_pitch"), s.get("g_yaw"))
    y += 84
    line("v2e EventEmulator (cpu)", YELLOW, 0.47, 20)
    rate = s.get("ev_rate")
    line(f"rate     {'--' if rate is None else f'{rate / 1e6:.3f} Mev/s (sim)'}")
    line(f"frame dt {fmt(s.get('frame_dt_ms'), 'ms', 1, 6)}   proc {fmt(s.get('proc_ms'), 'ms', 0, 4)}", GREY)
    line(f"thres +{s.get('pos', 0):.2f}/-{s.get('neg', 0):.2f} sig {s.get('sig', 0):.2f}", GREY)
    st = s.get("sim_t")
    line(f"sim t    {'--' if st is None else f'{st:.2f} s'}", GREY)
    return np.hstack([inten, evi, panel])


# ---------- node ----------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", default="", help="ROS image topic; default reads the Gazebo camera directly")
    ap.add_argument("--out", default="/kestrel/hud/event_debug_image")
    ap.add_argument("--world", default="default")
    ap.add_argument("--model", default="x500_gimbal_0")
    ap.add_argument("--pos-thres", type=float, default=0.2)
    ap.add_argument("--neg-thres", type=float, default=0.2)
    ap.add_argument("--sigma-thres", type=float, default=0.03)
    ap.add_argument("--cutoff-hz", type=float, default=0.0)
    ap.add_argument("--leak-rate-hz", type=float, default=0.1)
    ap.add_argument("--shot-noise-hz", type=float, default=0.0)
    ap.add_argument("--window-ms", type=float, default=0.0,
                    help="event integration window in sim ms; 0 = all events of the latest v2e step")
    ap.add_argument("--threads", type=int, default=4)
    ap.add_argument("--sample", help="after --sample-frames v2e frames, write the HUD with the most events to this PNG and exit")
    ap.add_argument("--sample-frames", type=int, default=15)
    args = ap.parse_args()

    import torch
    torch.set_num_threads(args.threads)
    from v2ecore.emulator import EventEmulator

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image
    from gz.msgs10.double_pb2 import Double
    from gz.msgs10.image_pb2 import Image as GzImage
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as GzNode, SubscribeOptions

    class V2eHud(Node):
        def __init__(self):
            super().__init__("kestrel_v2e_hud")
            self.lock = threading.Lock()
            self.state = {"pos": args.pos_thres, "neg": args.neg_thres, "sig": args.sigma_thres}
            self.luma = None
            self.events = []  # list of (t_end, ndarray) chunks inside the window
            self.emu = None
            self.t_prev = None
            self.busy = False
            self.processed = 0
            self.received = 0
            self.best = (-1, None)
            self.poses = 0
            self.cam_ids = None
            qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=2)
            self.pub = self.create_publisher(Image, args.out, 1)
            self.gz = GzNode()
            if args.image:
                self.create_subscription(Image, args.image, self.on_image, qos)
                src = args.image
            else:
                # Gazebo transport: no DDS fragmentation of 2.7 MB frames, sim-time stamps.
                src = f"/world/{args.world}/model/{args.model}/link/camera_link/sensor/camera/image"
                self.gz.subscribe(GzImage, src, self.on_gz_image)
            # dynamic_pose/info is ~250 Hz and parsed in pure Python; throttle it so
            # it does not starve the image/v2e thread of the GIL.
            opts = SubscribeOptions()
            opts.msgs_per_sec = 20
            self.gz.subscribe(Pose_V, f"/world/{args.world}/dynamic_pose/info", self.on_pose, opts)
            for ax in ("roll", "pitch", "yaw"):
                self.gz.subscribe(Double, f"/model/{args.model}/command/gimbal_{ax}", self._cmd_cb(ax))
            self.create_timer(0.2, self.tick)
            self.create_timer(30.0, lambda: self.get_logger().info(
                f"images rx {self.received}  v2e frames {self.processed}  pose msgs {self.poses}"))
            self.get_logger().info(f"v2e on {src} -> {args.out}")

        def _cmd_cb(self, ax):
            def cb(msg):
                with self.lock:
                    self.state[f"g_{ax}_cmd"] = math.degrees(msg.data)
            return cb

        def on_pose(self, msg):
            # Model pose is in world; link poses are relative to the model. Link
            # names repeat across models, so take the gimbal links that follow
            # our model entry, and latch their entity ids the first time.
            self.poses += 1
            links = {}
            model_q = model_z = None
            seen = False
            want = ("cgo3_mount_link", "cgo3_vertical_arm_link", "cgo3_horizontal_arm_link", "camera_link")
            for p in msg.pose:
                if p.name == args.model:
                    o = p.orientation
                    model_q = (o.w, o.x, o.y, o.z)
                    model_z = p.position.z
                    seen = True
                    continue
                if self.cam_ids is not None:
                    if p.id in self.cam_ids:
                        o = p.orientation
                        links[self.cam_ids[p.id]] = (o.w, o.x, o.y, o.z)
                elif seen and p.name in want and p.name not in links:
                    o = p.orientation
                    links[p.name] = (o.w, o.x, o.y, o.z, p.id)
            if self.cam_ids is None and len(links) == 4:
                self.cam_ids = {v[4]: k for k, v in links.items()}
                links = {k: v[:4] for k, v in links.items()}
            upd = {}
            if model_q is not None:
                r, pch, hd = enu_flu_to_ned_frd(model_q)
                upd.update(roll=r, pitch=pch, heading=hd, alt=model_z)
            if len(links) == 4:
                # Joint axes from the gimbal SDF, mapped so that + is yaw right,
                # roll right-side-down, pitch up (FRD body convention).
                upd["g_yaw"] = math.degrees(joint_angle(links["cgo3_mount_link"], links["cgo3_vertical_arm_link"], (0, 0, -1)))
                upd["g_roll"] = math.degrees(joint_angle(links["cgo3_vertical_arm_link"], links["cgo3_horizontal_arm_link"], (-1, 0, 0)))
                upd["g_pitch"] = math.degrees(joint_angle(links["cgo3_horizontal_arm_link"], links["camera_link"], (0, 1, 0)))
            with self.lock:
                self.state.update(upd)

        def on_image(self, msg):
            self.received += 1
            if self.busy:
                return  # drop: keep latency bounded rather than queue frames
            self.busy = True
            threading.Thread(target=self.process, args=(msg,), daemon=True).start()

        def on_gz_image(self, msg):
            self.received += 1
            if self.busy:
                return
            self.busy = True
            threading.Thread(target=self.process, args=(msg, True), daemon=True).start()

        def process(self, msg, from_gz=False):
            try:
                if from_gz:
                    t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
                    # gz.msgs.PixelFormatType: 2 L_INT8, 3 RGB_INT8, 4 RGBA_INT8, 7 BGR_INT8
                    enc = {2: "mono8", 3: "rgb8", 4: "rgba8", 7: "bgr8"}.get(msg.pixel_format_type, "")
                else:
                    t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                    enc = msg.encoding
                buf = np.frombuffer(bytes(msg.data), np.uint8)
                if enc in ("rgb8", "bgr8"):
                    img = buf.reshape(msg.height, msg.width, 3)
                    luma = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY if enc == "rgb8" else cv2.COLOR_BGR2GRAY)
                elif enc in ("rgba8", "bgra8"):
                    img = buf.reshape(msg.height, msg.width, 4)
                    luma = cv2.cvtColor(img, cv2.COLOR_RGBA2GRAY if enc == "rgba8" else cv2.COLOR_BGRA2GRAY)
                elif enc == "mono8":
                    luma = buf.reshape(msg.height, msg.width).copy()
                else:
                    return
                shape_changed = self.luma is not None and self.luma.shape != luma.shape
                if self.emu is None or shape_changed or (self.t_prev is not None and t <= self.t_prev) \
                        or (self.t_prev is not None and t - self.t_prev > 1.0):
                    # (Re)start: first frame, size change, sim time rewind, or a big gap.
                    self.emu = EventEmulator(
                        pos_thres=args.pos_thres, neg_thres=args.neg_thres, sigma_thres=args.sigma_thres,
                        cutoff_hz=args.cutoff_hz, leak_rate_hz=args.leak_rate_hz,
                        shot_noise_rate_hz=args.shot_noise_hz, device="cpu",
                        output_width=luma.shape[1], output_height=luma.shape[0])
                    # v2e starts its clock at t=0 and only updates it after the first
                    # frame, so with sim time far from 0 the first frame would integrate
                    # hours of leak. Start the emulator clock at this frame's stamp.
                    self.emu.t_previous = t
                    self.t_prev = None
                    with self.lock:
                        self.events = []
                t0 = time.monotonic()
                ev = self.emu.generate_events(luma, t)
                proc_ms = (time.monotonic() - t0) * 1e3
                dt = None if self.t_prev is None else t - self.t_prev
                self.t_prev = t
                ev = np.zeros((0, 4), np.float32) if ev is None else ev
                with self.lock:
                    self.luma = luma
                    self.events.append((t, ev))
                    if args.window_ms > 0:
                        lo = t - args.window_ms * 1e-3
                        self.events = [(te, e) for te, e in self.events if te > lo]
                    else:
                        self.events = self.events[-1:]
                    self.state.update(
                        sim_t=t, proc_ms=proc_ms, frame_dt_ms=None if dt is None else dt * 1e3,
                        ev_rate=None if not dt else len(ev) / dt)
                self.processed += 1
            except Exception as e:  # keep the node alive; report once per failure
                self.get_logger().error(f"v2e frame failed: {e!r}")
            finally:
                self.busy = False

        def compose(self):
            with self.lock:
                luma = self.luma
                chunks = [e for _, e in self.events]
                s = dict(self.state)
            ev = np.concatenate(chunks) if chunks else np.zeros((0, 4), np.float32)
            if args.window_ms > 0 and len(ev) and s.get("sim_t") is not None:
                ev = ev[ev[:, 0] > s["sim_t"] - args.window_ms * 1e-3]
            s["n_on"] = int((ev[:, 3] > 0).sum()) if len(ev) else 0
            s["n_off"] = int((ev[:, 3] < 0).sum()) if len(ev) else 0
            s["win_ms"] = args.window_ms if args.window_ms > 0 else (s.get("frame_dt_ms") or 0.0)
            return render(luma, ev, s), s["n_on"] + s["n_off"]

        def tick(self):
            if not rclpy.ok():
                return
            out, n_ev = self.compose()
            if args.sample and n_ev > self.best[0]:
                self.best = (n_ev, out)
            m = Image()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = "kestrel_hud"
            m.height, m.width = out.shape[:2]
            m.encoding = "rgb8"
            m.step = out.shape[1] * 3
            m.data = out.tobytes()
            try:
                self.pub.publish(m)
            except Exception:
                return  # context shut down (SIGINT/SIGTERM)
            if args.sample and self.processed >= args.sample_frames:
                cv2.imwrite(args.sample, cv2.cvtColor(self.best[1], cv2.COLOR_RGB2BGR))
                self.get_logger().info(f"wrote {args.sample} ({self.best[0]} events)")
                os._exit(0)  # gz transport threads do not tear down cleanly on SystemExit

    rclpy.init()
    node = V2eHud()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
