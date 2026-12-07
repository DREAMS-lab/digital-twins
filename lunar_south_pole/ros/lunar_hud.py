#!/usr/bin/env python3
"""Lunar south pole HUD: both vehicles' cameras with AR overlays, a site map and the plan.

    out  /lunar/hud/image   sensor_msgs/Image rgb8, 640 x 1200 at 5 Hz (rqt_image_view shows it)

Top: the rover's front camera. Middle: the hopper's forward camera. On both, drawn from
the vehicle's own PX4 estimate (what it believes, not Gazebo truth): the moonbase as a
wire box with its range, the apron the rover parks on, the hopper's survey ring with
the next waypoint, the other vehicle, the rover's line to its goal on the ground, a
horizon line and a heading tape. Bottom: the site map (sunlight map, base pad, ring,
tracks, both vehicles) and the navigation and planning state: mission stage, each
vehicle's mode, speed, height above ground, distance to its goal and nav source.

Inputs: /rover/camera/image, /dreams/fwd_camera/image, both PX4 odometries,
/rover/state, /dreams/state, /lunar/mission/plan, /lunar/mission/state, /clock.
LUNAR_NAV_ROVER / LUNAR_NAV_HOPPER (as start_lunar.sh has them) label the nav source.
"""
import array
import json
import math
import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image
from std_msgs.msg import String

from lunar_common import HOME_DIR, Px4, qrot, qrpy, qmul, sensors, site

W, H_CAM = 640, 480
H_PANEL = 240
RATE = 5.0
MAP_SPAN = 230.0              # m across the map panel
ORANGE, CYAN, MAGENTA, GREEN = (255, 160, 40), (60, 220, 255), (255, 90, 220), (90, 255, 120)
WHITE, GREY, YELLOW, RED = (235, 235, 235), (140, 140, 140), (255, 230, 60), (255, 70, 60)
FONT = cv2.FONT_HERSHEY_SIMPLEX


def text(img, s, org, scale=0.45, color=WHITE):
    x, y = int(org[0]), int(org[1])
    for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1)):
        cv2.putText(img, s, (x + dx, y + dy), FONT, scale, (0, 0, 0), 1, cv2.LINE_AA)
    cv2.putText(img, s, (x, y), FONT, scale, color, 1, cv2.LINE_AA)


class Cam:
    """A gz camera on a vehicle: link pose [x y z roll pitch yaw] in base_link, looks along link +X."""

    def __init__(self, extr, hfov, w=W, h=H_CAM):
        self.t = np.array(extr[:3], float)
        self.q = qrpy(*extr[3:])
        self.f = (w / 2) / math.tan(hfov / 2)
        self.cx, self.cy = w / 2, h / 2

    def project(self, pose, P):
        """Site points (N x 3) -> pixel (N x 2), in front (N)."""
        q = qmul(pose.q, self.q)
        o = pose.p + qrot(pose.q, self.t)
        c = np.array([qrot(np.r_[q[0], -q[1:]], p - o) for p in np.atleast_2d(P)])
        front = c[:, 0] > 0.5
        x = np.where(front, c[:, 0], 1.0)
        uv = np.stack([self.cx - self.f * c[:, 1] / x, self.cy - self.f * c[:, 2] / x], 1)
        return uv, front


class Hud(Node):
    def __init__(self):
        super().__init__("lunar_hud")
        self.site = site()
        sen = sensors()
        self.rcam = Cam(sen["rover"]["front_camera"], 1.274)
        self.hcam = Cam(sen["dreams"]["fwd_camera"], 1.2)
        self.z = np.load(f"{HOME_DIR}/terrain/height.npy")
        self.half = (self.z.shape[0] - 1) * 0.25 / 2
        self.base = self.site.get("moonbase")
        self.nav = (os.environ.get("LUNAR_NAV_ROVER", "truth"), os.environ.get("LUNAR_NAV_HOPPER", "truth"))
        self.rover, self.hopper = Px4(self, "rover", 1), Px4(self, "dreams", 2)
        self.img = {"rover": None, "hopper": None}
        self.rstate, self.hstate, self.plan, self.mstate = {}, {}, None, {}
        self.sim_t = 0.0
        self.tracks = {"rover": [], "hopper": []}
        self.create_subscription(Image, "/rover/camera/image", lambda m: self._img("rover", m), 2)
        self.create_subscription(Image, "/dreams/fwd_camera/image", lambda m: self._img("hopper", m), 2)
        self.create_subscription(String, "/rover/state", lambda m: self._json("rstate", m), 10)
        self.create_subscription(String, "/dreams/state", lambda m: self._json("hstate", m), 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/lunar/mission/plan", lambda m: self._json("plan", m), latched)
        self.create_subscription(String, "/lunar/mission/state", lambda m: self._json("mstate", m), 10)
        self.create_subscription(Clock, "/clock", self._on_clock, 10)
        self.pub = self.create_publisher(Image, "/lunar/hud/image", 2)
        self.map_bg, self.map_c = self._map_background()
        self.create_timer(1.0 / RATE, self.tick)

    # ---- inputs ----
    def _img(self, k, m):
        if m.encoding in ("rgb8", "bgr8") and m.width == W and m.height == H_CAM:
            a = np.frombuffer(bytes(m.data), np.uint8).reshape(H_CAM, W, 3)
            self.img[k] = (a[:, :, ::-1] if m.encoding == "bgr8" else a).copy(), time.time()

    def _json(self, k, m):
        try:
            setattr(self, k, json.loads(m.data))
        except ValueError:
            pass

    def _on_clock(self, m):
        self.sim_t = m.clock.sec + m.clock.nanosec * 1e-9

    def ground(self, x, y):
        i = int(np.clip((y + self.half) / 0.25, 0, self.z.shape[0] - 1))
        j = int(np.clip((x + self.half) / 0.25, 0, self.z.shape[1] - 1))
        return float(self.z[i, j])

    # ---- AR on one camera ----
    def ar(self, img, cam, pose, me):
        if pose is None:
            text(img, "NO ESTIMATE", (250, 240), 0.7, RED)
            return

        def line(P, color, width=1, dashed=False):
            uv, front = cam.project(pose, np.asarray(P, float))
            for k in range(len(uv) - 1):
                if front[k] and front[k + 1] and not (dashed and k % 2):
                    a, b = uv[k], uv[k + 1]
                    if max(abs(a).max(), abs(b).max()) < 5000:
                        cv2.line(img, tuple(int(v) for v in a), tuple(int(v) for v in b), color, width, cv2.LINE_AA)

        def label(P, s, color, dy=-8):
            uv, front = cam.project(pose, np.asarray([P], float))
            if front[0] and -50 < uv[0][0] < W + 50 and -50 < uv[0][1] < H_CAM + 50:
                u, v = np.clip(uv[0], [4, 14], [W - 8 * len(s), H_CAM - 4])
                text(img, s, (u, v + dy), 0.45, color)
                return uv[0]
            return None

        # horizon (level line far ahead) and heading tape
        yaw = pose.yaw
        far = [pose.p + 2000 * np.array([math.cos(yaw + a), math.sin(yaw + a), 0.0]) for a in np.linspace(-0.9, 0.9, 19)]
        line(far, GREY)
        cv2.rectangle(img, (170, 4), (470, 24), (0, 0, 0), -1)
        hd = math.degrees(yaw) % 360
        for d in range(-40, 41, 10):
            u = int(320 + d * 3.5)
            mark = (hd + d) % 360
            cv2.line(img, (u, 18), (u, 24), WHITE, 1)
            if (round(mark) % 30) < 10 and d % 10 == 0:
                text(img, f"{int(mark - mark % 10):03d}", (u - 11, 16), 0.35)
        cv2.line(img, (320, 4), (320, 26), YELLOW, 2)

        b = self.base
        if b:
            fp = b["footprint"]
            lo, hi = np.array(fp["min"]), np.array(fp["max"])
            c, s = math.cos(b["yaw"]), math.sin(b["yaw"])
            o = np.array([b["x"], b["y"], b["z"]])
            corners = [o + np.array([c * x - s * y, s * x + c * y, zz])
                       for zz in (lo[2], hi[2]) for x, y in ((lo[0], lo[1]), (hi[0], lo[1]), (hi[0], hi[1]), (lo[0], hi[1]))]
            for ring in (corners[:4], corners[4:]):
                line(ring + ring[:1], ORANGE, 2)
            for k in range(4):
                line([corners[k], corners[k + 4]], ORANGE, 1)
            d = float(np.linalg.norm(o[:2] - pose.p[:2]))
            label(o + [0, 0, hi[2] + 3], f"MOONBASE {d:.0f} m", ORANGE)
            a = np.array([b["apron"]["x"], b["apron"]["y"], b["apron"]["z"] + 0.05])
            circ = [a + [3 * math.cos(t), 3 * math.sin(t), 0] for t in np.linspace(0, 2 * math.pi, 25)]
            line(circ, CYAN, 2)
            label(a + [0, 0, 1.0], f"APRON {np.linalg.norm(a[:2] - pose.p[:2]):.0f} m", CYAN, dy=22)

        plan = self.plan
        if plan:
            ring = [np.array([x, y, plan["survey_z"]]) for x, y in plan["ring"]]
            line(ring + ring[:1], MAGENTA, 1, dashed=True)
            k = int(self.mstate.get("ring_k", 0) or 0)
            if self.mstate.get("stage") in ("transit", "survey") and k < len(ring):
                label(ring[k], f"WP {k + 1}/{len(ring)}", MAGENTA)
                uv, front = cam.project(pose, ring[k][None])
                if front[0]:
                    u, v = (int(t) for t in uv[0])
                    cv2.drawMarker(img, (u, v), MAGENTA, cv2.MARKER_DIAMOND, 14, 2)

        # the rover's line to its goal, on the ground
        r = self.rover.pose
        goal = self.rstate.get("goal")
        if r is not None and goal and self.rstate.get("mode") == "drive":
            n = max(2, int(math.dist(r.p[:2], goal)))
            pts = [np.array([x, y, self.ground(x, y) + 0.1]) for x, y in
                   zip(np.linspace(r.p[0], goal[0], n), np.linspace(r.p[1], goal[1], n))]
            line(pts, GREEN, 2, dashed=True)

        other = self.hopper.pose if me == "rover" else self.rover.pose
        if other is not None:
            uv, front = cam.project(pose, other.p[None])
            if front[0] and 0 <= uv[0][0] < W and 0 <= uv[0][1] < H_CAM:
                u, v = (int(t) for t in uv[0])
                cv2.rectangle(img, (u - 10, v - 10), (u + 10, v + 10), YELLOW, 1)
                name = "HOPPER" if me == "rover" else "ROVER"
                text(img, f"{name} {np.linalg.norm(other.p - pose.p):.0f} m", (u + 13, v - 6), 0.42, YELLOW)

    # ---- map ----
    def _map_background(self):
        lit = cv2.imread(self.site["lit_map"]["file"], cv2.IMREAD_GRAYSCALE)
        sp = self.site["spawn"]
        c = np.array([sp["x"], sp["y"]])
        if self.base:
            c = (c + np.array([self.base["x"], self.base["y"]])) / 2
        n = lit.shape[0]
        x0, y0 = int(c[0] - MAP_SPAN / 2 + n / 2), int(n / 2 - (c[1] + MAP_SPAN / 2))
        crop = lit[max(y0, 0):y0 + int(MAP_SPAN), max(x0, 0):x0 + int(MAP_SPAN)]
        crop = cv2.resize(crop, (H_PANEL, H_PANEL), interpolation=cv2.INTER_AREA)
        bg = (np.stack([crop] * 3, -1).astype(np.float32) * 0.45).astype(np.uint8)
        return bg, c

    def to_map(self, x, y):
        s = H_PANEL / MAP_SPAN
        return int((x - self.map_c[0]) * s + H_PANEL / 2), int(H_PANEL / 2 - (y - self.map_c[1]) * s)

    def draw_map(self, panel):
        m = self.map_bg.copy()
        b = self.base
        if b:
            fp = b["footprint"]
            lo, hi = fp["min"], fp["max"]
            c, s = math.cos(b["yaw"]), math.sin(b["yaw"])
            poly = [self.to_map(b["x"] + c * x - s * y, b["y"] + s * x + c * y)
                    for x, y in ((lo[0], lo[1]), (hi[0], lo[1]), (hi[0], hi[1]), (lo[0], hi[1]))]
            cv2.polylines(m, [np.array(poly)], True, ORANGE, 1, cv2.LINE_AA)
            cv2.circle(m, self.to_map(b["x"], b["y"]), int(b["pad_radius_m"] * H_PANEL / MAP_SPAN), (120, 90, 30), 1)
            cv2.circle(m, self.to_map(b["apron"]["x"], b["apron"]["y"]), 3, CYAN, -1)
        if self.plan:
            ring = [self.to_map(x, y) for x, y in self.plan["ring"]]
            cv2.polylines(m, [np.array(ring)], True, MAGENTA, 1, cv2.LINE_AA)
        for k, color in (("rover", GREEN), ("hopper", MAGENTA)):
            tr = self.tracks[k]
            if len(tr) > 1:
                cv2.polylines(m, [np.array([self.to_map(*p) for p in tr])], False, color, 1, cv2.LINE_AA)
        for pose, color in ((self.rover.pose, GREEN), (self.hopper.pose, YELLOW)):
            if pose is not None:
                u, v = self.to_map(*pose.p[:2])
                a = pose.yaw
                tri = [(u + 7 * math.cos(a), v - 7 * math.sin(a)), (u + 4 * math.cos(a + 2.5), v - 4 * math.sin(a + 2.5)),
                       (u + 4 * math.cos(a - 2.5), v - 4 * math.sin(a - 2.5))]
                cv2.fillPoly(m, [np.array(tri, np.int32)], color)
        cv2.rectangle(m, (0, 0), (H_PANEL - 1, H_PANEL - 1), GREY, 1)
        text(m, f"SITE MAP {MAP_SPAN:.0f} m", (6, 16), 0.4, GREY)
        panel[:, :H_PANEL] = m

    def draw_text(self, panel):
        x0, y, dy = H_PANEL + 10, 20, 19
        ms, r, h = self.mstate, self.rover.pose, self.hopper.pose
        stage = (ms.get("stage") or "idle").upper()
        if ms.get("stage") in ("transit", "survey"):
            stage += f"  WP {min(int(ms.get('ring_k') or 0) + 1, int(ms.get('ring_n') or 0))}/{ms.get('ring_n')}"
        text(panel, f"MOONBASE MISSION  {stage}" + (f"  t+{ms['t']:.0f} s" if ms.get("t") else ""), (x0, y), 0.45, YELLOW)
        y += dy
        if ms.get("note"):
            text(panel, ms["note"][:48], (x0, y), 0.4, GREY)
            y += dy
        rs = self.rstate
        text(panel, f"ROVER   nav {self.nav[0].upper()}  {rs.get('mode', '?')}  "
                    f"{(rs.get('speed') or 0):.2f} m/s", (x0, y), 0.45, GREEN)
        y += dy
        if r is not None:
            to = f"  to goal {math.dist(r.p[:2], rs['goal']):.1f} m" if rs.get("goal") else ""
            text(panel, f"  ({r.p[0]:.1f}, {r.p[1]:.1f})  hdg {math.degrees(r.yaw) % 360:.0f}{to}", (x0, y), 0.4)
            y += dy
        hs = self.hstate
        text(panel, f"HOPPER  nav {self.nav[1].upper()}  {hs.get('mode', '?')}  "
                    f"{(hs.get('speed') or 0):.2f} m/s", (x0, y), 0.45, MAGENTA)
        y += dy
        if h is not None:
            agl = h.p[2] - self.ground(*h.p[:2])
            tgt = hs.get("target")
            to = f"  to tgt {math.dist(h.p, tgt):.1f} m" if tgt and hs.get("mode") == "fly" else ""
            pad = "  on pad" if hs.get("pad") == "attached" else ""
            text(panel, f"  ({h.p[0]:.1f}, {h.p[1]:.1f})  AGL {agl:.1f} m{to}{pad}", (x0, y), 0.4)
            y += dy
        if self.base and r is not None:
            text(panel, f"BASE    rover {math.dist(r.p[:2], (self.base['x'], self.base['y'])):.0f} m"
                        + (f"  hopper {math.dist(h.p[:2], (self.base['x'], self.base['y'])):.0f} m" if h is not None else ""),
                 (x0, y), 0.45, ORANGE)
            y += dy
        sun = self.site["sun"]
        text(panel, f"SUN az {sun['azimuth_deg']} el {sun['elevation_deg']:.1f}  g 1.62  sim {self.sim_t:.0f} s",
             (x0, H_PANEL - 12), 0.4, GREY)

    # ---- compose ----
    def camera(self, k, cam, pose, title, color):
        got = self.img[k]
        if got is None or time.time() - got[1] > 3.0:
            img = np.zeros((H_CAM, W, 3), np.uint8)
            text(img, "NO VIDEO", (270, 250), 0.7, RED)
        else:
            img = got[0].copy()
        try:
            self.ar(img, cam, pose, k)
        except Exception as e:  # noqa: BLE001 - a bad frame must not stop the HUD
            text(img, f"AR error: {e}"[:60], (8, 470), 0.4, RED)
        text(img, title, (8, 44), 0.5, color)
        return img

    def tick(self):
        for k, px in (("rover", self.rover), ("hopper", self.hopper)):
            if px.pose is not None:
                tr = self.tracks[k]
                p = tuple(px.pose.p[:2])
                if not tr or math.dist(tr[-1], p) > 0.5:
                    tr.append(p)
                    del tr[:-3000]
        top = self.camera("rover", self.rcam, self.rover.pose, "ROVER FRONT CAMERA", GREEN)
        mid = self.camera("hopper", self.hcam, self.hopper.pose, "HOPPER FORWARD CAMERA", MAGENTA)
        panel = np.zeros((H_PANEL, W, 3), np.uint8)
        self.draw_map(panel)
        self.draw_text(panel)
        frame = np.vstack([top, mid, panel])
        m = Image()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "lunar_hud"
        m.height, m.width, m.encoding, m.step = frame.shape[0], W, "rgb8", 3 * W
        m.data = array.array("B", frame.tobytes())
        self.pub.publish(m)


def main():
    rclpy.init()
    rclpy.spin(Hud())


if __name__ == "__main__":
    main()
