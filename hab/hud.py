#!/usr/bin/env python3
"""Debug HUD for the hab payload camera.

Publishes /<ns>/hud/image (rgb8) at 5 Hz: the live camera with a horizon and a
rover marker, plus a panel of the attitude, altitude, reaction-wheel spin,
camera pitch, and the offboard commands.

  python3 hud.py --ns hab --world default --model hab_payload_2 --track earth_rover_1
  python3 hud.py --sample /tmp/hab_hud_sample.png
"""
import argparse
import math
import os
import sys
import threading
import time

os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")

import numpy as np
from PIL import Image as PilImage
from PIL import ImageDraw, ImageFont

PITCH_MIN_DEG = -90.0
PITCH_MAX_DEG = 45.0
HFOV = 1.0
PANEL_W = 300

WHITE = (235, 235, 235)
YELLOW = (255, 214, 70)
CYAN = (70, 220, 255)
GREEN = (90, 230, 130)
RED = (255, 90, 80)
ORANGE = (255, 160, 60)
GREY = (150, 150, 158)
DIM = (18, 20, 24)

NAV = {
    0: "MANUAL",
    1: "ALTCTL",
    2: "POSCTL",
    3: "MISSION",
    4: "LOITER",
    5: "RTL",
    14: "OFFBOARD",
    15: "STABILIZED",
    17: "TAKEOFF",
    18: "LAND",
}


def wrap(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def rpy(q):
    w, x, y, z = q
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def font(size, bold=False):
    name = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
    path = f"/usr/share/fonts/truetype/dejavu/{name}"
    try:
        return ImageFont.truetype(path, size)
    except OSError:
        return ImageFont.load_default()


def deg_text(value, digits=1):
    if value is None or not math.isfinite(value):
        return "  —"
    return f"{value:+6.{digits}f} deg"


def num_text(value, unit, digits=1):
    if value is None or not math.isfinite(value):
        return "—"
    return f"{value:+.{digits}f} {unit}"


def spin_word(rad_s):
    if rad_s is None:
        return "—"
    if rad_s > 0.4:
        return "CCW"
    if rad_s < -0.4:
        return "CW"
    return "STOP"


def bar(draw, x, y, w, h, value, limit, color):
    draw.rectangle([x, y, x + w, y + h], outline=(70, 74, 82))
    if value is None or limit <= 0:
        return
    mid = x + w / 2.0
    end = mid + max(-1.0, min(1.0, value / limit)) * (w / 2.0 - 1)
    draw.rectangle([min(mid, end), y + 1, max(mid, end), y + h - 1], fill=color)


def shadow(draw, xy, text, fill, fnt):
    x, y = xy
    draw.text((x + 1, y + 1), text, font=fnt, fill=(0, 0, 0))
    draw.text((x, y), text, font=fnt, fill=fill)


def project(w, h, roll, yaw_err, elev, los):
    """Pixel of a direction. yaw_err > 0 is to the right. elev and los are +up, radians."""
    fx = (w / 2.0) / math.tan(HFOV / 2.0)
    fy = fx
    yaw_err = max(-1.2, min(1.2, yaw_err))
    rel = max(-1.2, min(1.2, elev - los))
    du = fx * math.tan(yaw_err)
    dv = -fy * math.tan(rel)
    c, s = math.cos(-roll), math.sin(-roll)
    return w / 2.0 + c * du - s * dv, h / 2.0 + s * du + c * dv


def draw_camera(img, s):
    draw = ImageDraw.Draw(img)
    w, h = img.size
    fnt = font(15, bold=True)
    small = font(13)
    roll = math.radians(s.get("roll") or 0.0)
    pitch = math.radians(s.get("pitch") or 0.0)
    cam = s.get("cam")
    los = pitch + (math.radians(cam) if cam is not None else 0.0)
    # Horizon through the boresight azimuth, tilted by roll.
    if s.get("roll") is not None:
        hu, hv = project(w, h, roll, 0.0, 0.0, los)
        ang = -roll
        dx, dy = math.cos(ang) * 420, math.sin(ang) * 420
        draw.line([(hu - dx, hv - dy), (hu + dx, hv + dy)], fill=(190, 190, 200), width=1)
    cx, cy = w / 2.0, h / 2.0
    draw.line([(cx - 28, cy), (cx - 8, cy)], fill=YELLOW, width=1)
    draw.line([(cx + 8, cy), (cx + 28, cy)], fill=YELLOW, width=1)
    draw.line([(cx, cy - 28), (cx, cy - 8)], fill=YELLOW, width=1)
    draw.line([(cx, cy + 8), (cx, cy + 28)], fill=YELLOW, width=1)

    yaw_err = s.get("yaw_err")
    elev = s.get("elev")
    in_frame = None
    if yaw_err is not None and elev is not None:
        u, v = project(w, h, roll, math.radians(yaw_err), math.radians(elev), los)
        in_frame = 6 <= u < w - 6 and 6 <= v < h - 6
        if in_frame:
            draw.ellipse([u - 11, v - 11, u + 11, v + 11], outline=CYAN, width=2)
            shadow(draw, (u + 14, v - 8), "rover", CYAN, small)
        else:
            du, dv = u - cx, v - cy
            scale = 0.0
            if abs(du) > 1e-3:
                scale = ((18 if du < 0 else w - 18) - cx) / du
            if abs(dv) > 1e-3:
                sy = ((18 if dv < 0 else h - 18) - cy) / dv
                scale = sy if scale <= 0 else min(scale, sy)
            if scale > 0:
                eu, ev = cx + du * scale, cy + dv * scale
                draw.line([(cx + du * scale * 0.55, cy + dv * scale * 0.55), (eu, ev)], fill=ORANGE, width=2)
                draw.ellipse([eu - 5, ev - 5, eu + 5, ev + 5], fill=ORANGE)
                shadow(draw, (min(w - 70, max(4, eu + 8)), min(h - 18, max(4, ev - 8))), "rover", ORANGE, small)
    s["in_frame"] = in_frame

    alt = s.get("alt")
    alt_s = "alt —" if alt is None else f"alt {alt:.1f} m"
    cam_s = "cam —" if cam is None else f"cam {cam:+.1f} deg"
    shadow(draw, (8, 6), alt_s, WHITE, fnt)
    shadow(draw, (8, 24), cam_s, WHITE, small)
    climb = s.get("climb_on")
    if climb is False:
        shadow(draw, (8, h - 22), "HOLD", YELLOW, fnt)
    elif climb is True:
        shadow(draw, (8, h - 22), "CLIMB", GREEN, fnt)


def draw_panel(s):
    h = 480
    img = PilImage.new("RGB", (PANEL_W, h), DIM)
    draw = ImageDraw.Draw(img)
    title = font(14, bold=True)
    body = font(13)
    y = 6

    def line(text, fill=WHITE, fnt=body, step=16):
        nonlocal y
        draw.text((10, y), text, font=fnt, fill=fill)
        y += step

    line("hab payload", YELLOW, title, 18)
    armed = "ARMED" if s.get("armed") else "DISARMED"
    mode = s.get("mode") or "—"
    line(f"{armed}   {mode}", GREEN if s.get("armed") and s.get("offboard") else ORANGE, title, 17)
    line(f"guidance   {s.get('guidance') or '—'}", CYAN)

    line(f"roll      {deg_text(s.get('roll'))}")
    line(f"pitch     {deg_text(s.get('pitch'))}")
    line(f"yaw       {deg_text(s.get('yaw'))}")
    line(f"yaw rate  {num_text(s.get('yaw_rate'), 'deg/s')}")
    line(f"yaw sp    {deg_text(s.get('yaw_sp'))}")
    err = s.get("yaw_err")
    err_fill = GREEN if err is not None and abs(err) < 8 else WHITE
    line(f"yaw err   {deg_text(err)}", err_fill)
    line(f"att sp    r {deg_text(s.get('roll_sp'))}  p {deg_text(s.get('pitch_sp'))}")
    line(f"thrust    {num_text(s.get('thrust'), '', 2)}")

    alt = s.get("alt")
    line(f"altitude  {'—' if alt is None else f'{alt:6.1f} m'}")
    line(f"climb     {num_text(s.get('climb'), 'm/s')}")
    climb_on = s.get("climb_on")
    climb_s = {True: "ON", False: "HOLD", None: "—"}[climb_on]
    line(f"lift      {climb_s}", GREEN if climb_on else YELLOW)
    rng = s.get("rng")
    line(f"range     {'—' if rng is None else f'{rng:5.0f} m'}")

    y += 2
    line("camera", YELLOW, title, 17)
    line(f"pitch     {deg_text(s.get('cam'))}")
    line(f"pitch sp  {deg_text(s.get('cam_sp'))}")
    elev = s.get("elev")
    line(f"elev      {deg_text(elev)}")
    if elev is not None and (elev < PITCH_MIN_DEG or elev > PITCH_MAX_DEG):
        line("gimbal    STOP", RED, title, 16)
    where = s.get("in_frame")
    if where is True:
        line("rover     in frame", GREEN, title, 16)
    elif where is False:
        line("rover     out of frame", RED, title, 16)
    else:
        line("rover     —")

    y += 2
    line("wheels  +Z from above", YELLOW, title, 17)
    for name, rate, cmd in (
        ("top", s.get("w_top"), s.get("cmd_top")),
        ("bot", s.get("w_bot"), s.get("cmd_bot")),
    ):
        word = spin_word(rate)
        rate_s = "—" if rate is None else f"{rate:+6.1f} rad/s"
        line(f"{name}  {word:4}  {rate_s}", CYAN if word == "CCW" else ORANGE if word == "CW" else WHITE)
        bar(draw, 10, y, 150, 7, rate, 80.0, CYAN if (rate or 0) >= 0 else ORANGE)
        cmd_s = "—" if cmd is None else f"{cmd:+5.1f}"
        draw.text((168, y - 2), f"cmd {cmd_s}", font=body, fill=GREY)
        y += 14
    return img


def render(frame, state):
    """frame: HxWx3 rgb uint8, or None. Returns a PIL image (camera | panel)."""
    if frame is None:
        cam = PilImage.new("RGB", (640, 480), (12, 16, 22))
        draw = ImageDraw.Draw(cam)
        shadow(draw, (180, 230), "waiting for camera", YELLOW, font(18, bold=True))
    else:
        cam = PilImage.fromarray(frame, "RGB")
    draw_camera(cam, state)
    panel = draw_panel(state)
    if panel.size[1] != cam.size[1]:
        panel = panel.resize((PANEL_W, cam.size[1]))
    out = PilImage.new("RGB", (cam.size[0] + PANEL_W, cam.size[1]), DIM)
    out.paste(cam, (0, 0))
    out.paste(panel, (cam.size[0], 0))
    return out


def sample(path):
    frame = np.zeros((480, 640, 3), np.uint8)
    frame[:] = (150, 190, 220)
    frame[260:] = (70, 110, 60)
    state = {
        "armed": True,
        "offboard": True,
        "mode": "OFFBOARD",
        "guidance": "attitude",
        "roll": 1.2,
        "pitch": -0.4,
        "yaw": -47.2,
        "yaw_rate": 3.5,
        "yaw_sp": -46.4,
        "yaw_err": 0.8,
        "roll_sp": 0.0,
        "pitch_sp": 0.0,
        "thrust": 0.0,
        "alt": 1.4,
        "climb": 0.0,
        "climb_on": False,
        "rng": 18,
        "cam": -3.1,
        "cam_sp": -3.2,
        "elev": -3.2,
        "w_top": 22.0,
        "w_bot": -14.5,
        "cmd_top": 8.0,
        "cmd_bot": -6.0,
    }
    render(frame, state).save(path)
    print(path)


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image

    from gz.msgs10.actuators_pb2 import Actuators
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.model_pb2 import Model
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as GzNode

    from px4_msgs.msg import OffboardControlMode, SensorCombined, VehicleAttitude, VehicleAttitudeSetpoint
    from px4_msgs.msg import VehicleCommand, VehicleStatus

    qos_out = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=5,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    qos_in = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=5,
    )

    class Hud(Node):
        def __init__(self, ns, world, model, track):
            super().__init__("hab_hud")
            self.model = model
            self.track = track
            self.lock = threading.Lock()
            self.frame = None
            self.frame_t = 0.0
            self.roll = self.pitch = self.yaw = None
            self.yaw_rate = None
            self.yaw_sp = self.roll_sp = self.pitch_sp = None
            self.thrust = None
            self.guidance = None
            self.armed = False
            self.offboard = False
            self.mode = None
            self.cam = None
            self.cam_sp = None
            self.w_top = self.w_bot = None
            self.cmd_top = self.cmd_bot = None
            self.hab = self.rover = None
            self.alt_prev = None
            self.alt_t = None
            self.climb = None
            self.climb_on = False
            out = f"/{ns}/fmu/out/"
            inn = f"/{ns}/fmu/in/"
            self.create_subscription(Image, f"/{ns}/camera/image", self.on_image, qos_in)
            self.create_subscription(VehicleAttitude, out + "vehicle_attitude", self.on_att, qos_out)
            self.create_subscription(VehicleStatus, out + "vehicle_status_v1", self.on_status, qos_out)
            self.create_subscription(SensorCombined, out + "sensor_combined", self.on_rate, qos_out)
            self.create_subscription(VehicleAttitudeSetpoint, inn + "vehicle_attitude_setpoint", self.on_sp, qos_in)
            self.create_subscription(OffboardControlMode, inn + "offboard_control_mode", self.on_mode, qos_in)
            self.create_subscription(VehicleCommand, inn + "vehicle_command", self.on_cmd, qos_in)
            self.pub = self.create_publisher(Image, f"/{ns}/hud/image", 1)
            self.gz = GzNode()
            self.gz.subscribe(Model, f"/world/{world}/model/{model}/joint_state", self.on_joint)
            self.gz.subscribe(Pose_V, f"/world/{world}/dynamic_pose/info", self.on_pose)
            self.gz.subscribe(Actuators, f"/model/{model}/command/motor_speed", self.on_act)
            self.gz.subscribe(Boolean, f"/model/{model}/lift_enable", self.on_lift)
            self.create_timer(0.2, self.tick)

        def on_image(self, msg):
            enc = msg.encoding
            buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
            try:
                if enc == "rgb8":
                    arr = buf.reshape(msg.height, msg.width, 3)
                elif enc == "bgr8":
                    arr = buf.reshape(msg.height, msg.width, 3)[:, :, ::-1]
                elif enc == "rgba8":
                    arr = buf.reshape(msg.height, msg.width, 4)[:, :, :3]
                elif enc == "bgra8":
                    arr = buf.reshape(msg.height, msg.width, 4)[:, :, 2::-1]
                elif enc == "mono8":
                    g = buf.reshape(msg.height, msg.width)
                    arr = np.stack([g, g, g], axis=-1)
                else:
                    return
            except ValueError:
                return
            with self.lock:
                self.frame = np.ascontiguousarray(arr)
                self.frame_t = time.monotonic()

        def on_att(self, msg):
            roll, pitch, yaw = rpy(msg.q)
            with self.lock:
                self.roll, self.pitch, self.yaw = roll, pitch, yaw

        def on_rate(self, msg):
            with self.lock:
                self.yaw_rate = float(msg.gyro_rad[2])

        def on_status(self, msg):
            with self.lock:
                self.armed = msg.arming_state == 2
                self.offboard = msg.nav_state == 14
                self.mode = NAV.get(int(msg.nav_state), f"nav {int(msg.nav_state)}")

        def on_sp(self, msg):
            roll, pitch, yaw = rpy(msg.q_d)
            with self.lock:
                self.roll_sp, self.pitch_sp, self.yaw_sp = roll, pitch, yaw
                self.thrust = float(msg.thrust_body[2])

        def on_mode(self, msg):
            flags = []
            for name in ("position", "velocity", "acceleration", "attitude", "body_rate",
                         "thrust_and_torque", "direct_actuator"):
                if getattr(msg, name, False):
                    flags.append(name)
            with self.lock:
                self.guidance = " ".join(flags) if flags else "—"

        def on_cmd(self, msg):
            if msg.command != VehicleCommand.VEHICLE_CMD_DO_MOUNT_CONTROL:
                return
            with self.lock:
                self.cam_sp = float(msg.param1)

        def on_joint(self, msg):
            got = {}
            for joint in msg.joint:
                got[joint.name] = (joint.axis1.position, joint.axis1.velocity)
            with self.lock:
                if "camera_pitch" in got:
                    self.cam = got["camera_pitch"][0]
                if "wheel_top_spin" in got:
                    self.w_top = got["wheel_top_spin"][1]
                if "wheel_bottom_spin" in got:
                    self.w_bot = got["wheel_bottom_spin"][1]

        def on_pose(self, msg):
            hab = rover = None
            for pose in msg.pose:
                if pose.name == self.model:
                    hab = (pose.position.x, pose.position.y, pose.position.z)
                elif self.track and pose.name == self.track:
                    rover = (pose.position.x, pose.position.y, pose.position.z)
            if hab is None and rover is None:
                return
            now = time.monotonic()
            with self.lock:
                if hab is not None:
                    if self.alt_prev is not None and self.alt_t is not None:
                        dt = now - self.alt_t
                        if dt > 0.05:
                            raw = (hab[2] - self.alt_prev) / dt
                            self.climb = raw if self.climb is None else 0.6 * self.climb + 0.4 * raw
                    self.alt_prev = hab[2]
                    self.alt_t = now
                    self.hab = hab
                if rover is not None:
                    self.rover = rover

        def on_act(self, msg):
            with self.lock:
                self.cmd_top = float(msg.velocity[0]) if len(msg.velocity) > 0 else 0.0
                self.cmd_bot = float(msg.velocity[1]) if len(msg.velocity) > 1 else 0.0

        def on_lift(self, msg):
            if msg.data:
                with self.lock:
                    self.climb_on = True

        def snapshot(self):
            with self.lock:
                hab, rover = self.hab, self.rover
                yaw = self.yaw
                frame = None if self.frame is None or time.monotonic() - self.frame_t > 1.5 else self.frame.copy()
                s = {
                    "armed": self.armed,
                    "offboard": self.offboard,
                    "mode": self.mode,
                    "guidance": self.guidance,
                    "roll": None if self.roll is None else math.degrees(self.roll),
                    "pitch": None if self.pitch is None else math.degrees(self.pitch),
                    "yaw": None if yaw is None else math.degrees(yaw),
                    "yaw_rate": None if self.yaw_rate is None else math.degrees(self.yaw_rate),
                    "yaw_sp": None if self.yaw_sp is None else math.degrees(self.yaw_sp),
                    "roll_sp": None if self.roll_sp is None else math.degrees(self.roll_sp),
                    "pitch_sp": None if self.pitch_sp is None else math.degrees(self.pitch_sp),
                    "thrust": self.thrust,
                    "alt": None if hab is None else hab[2],
                    "climb": self.climb,
                    "climb_on": self.climb_on,
                    "cam": None if self.cam is None else math.degrees(self.cam),
                    "cam_sp": self.cam_sp,
                    "w_top": self.w_top,
                    "w_bot": self.w_bot,
                    "cmd_top": self.cmd_top,
                    "cmd_bot": self.cmd_bot,
                    "rng": None,
                    "elev": None,
                    "yaw_err": None,
                }
            if hab is not None and rover is not None:
                dx, dy = rover[0] - hab[0], rover[1] - hab[1]
                dz = rover[2] - hab[2]
                horiz = math.hypot(dx, dy)
                if horiz >= 0.3:
                    bearing = math.atan2(dx, dy)
                    s["rng"] = horiz
                    s["elev"] = math.degrees(math.atan2(dz, horiz))
                    if yaw is not None:
                        s["yaw_err"] = math.degrees(wrap(bearing - yaw))
            return frame, s

        def tick(self):
            frame, state = self.snapshot()
            img = render(frame, state)
            msg = Image()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "hab_camera"
            msg.height = img.size[1]
            msg.width = img.size[0]
            msg.encoding = "rgb8"
            msg.is_bigendian = 0
            msg.step = msg.width * 3
            msg.data = img.tobytes()
            self.pub.publish(msg)

    ap = argparse.ArgumentParser()
    ap.add_argument("--ns", default="hab")
    ap.add_argument("--world", default="default")
    ap.add_argument("--model", default="hab_payload_2")
    ap.add_argument("--track", default="earth_rover_1")
    args = ap.parse_args()
    rclpy.init()
    node = Hud(args.ns, args.world, args.model, args.track or None)
    print(f"hab hud on /{args.ns}/hud/image", flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--sample":
        sample(sys.argv[2] if len(sys.argv) > 2 else "/tmp/hab_hud_sample.png")
    else:
        main()
