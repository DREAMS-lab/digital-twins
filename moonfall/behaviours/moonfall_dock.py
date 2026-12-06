#!/usr/bin/env python3
"""moonfall-dreams axial docking in lunar orbit.

The station holds the reference-orbit origin, docking axis radial (belly port
toward the Moon), and spins about that axis. The chaser starts on the axis
below it and, like the Endurance docking in Interstellar, matches the spin and
closes along the axis until the latch welds it into the belly port.

    hold    both craft settle; the chaser sits HOLD_D below the port, not spinning
    match   the chaser spins up to the station's rate and phase
    close   the stand-off shrinks at CLOSE_SPEED to the nest
    latch   inside the gate, the chaser asks the LinkAttacher to weld
    docked  the chaser goes quiet; the station keeps the stack spinning

Guidance (chaser):
    truth   relative pose from Gazebo (the baseline)
    vision  own attitude, rates and velocity from PX4's EKF; the station's pose
            relative to the chaser from the up camera's AprilTags (moonfall_vision),
            smoothed by an alpha-beta filter that also coasts on PX4's velocity
            when no tag is in view (the last centimetres, where the plate fills
            the image). Gazebo only grades.
The station is the target, not the experiment, and always flies on truth.

Each craft runs a position PD and an attitude PD. On truth, the
Clohessy-Wiltshire force the dynamics plugin applies is cancelled; on vision it
is left to the feedback (a few micronewtons at these ranges).

HUD: /dreams/hud/debug_image (sensor_msgs/Image, 10 Hz), see moonfall_hud.

usage: moonfall_dock.py [--spin DEG_S] [--vision] [--hud-only] [--log FILE]
"""
import argparse
import collections
import array
import json
import signal
import threading
import time

import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from px4_msgs.msg import VehicleOdometry
from sensor_msgs.msg import Image as RosImage

from moonfall_common import (CRAFT, INERTIA, MASS, QOS_OUT, Dock, Px4Offboard, Truth, att_error, cw_force,
                             qconj, qrot, qyaw, wrap, yaw_of)

RATE = 50.0
HOLD_D = 1.5
NEST_D = 0.17
CLOSE_SPEED = 0.04
GATE_POS = 0.04
GATE_ANG = np.radians(5.0)
SETTLE_S = 5.0
# Spin-rate match gate, deg/s; on vision the station's rate is a filtered camera derivative.
RATE_GATE = {False: 1.0, True: 2.0}
# Share of the last SETTLE_S that must pass the gates (camera noise trips single ticks).
SETTLE_SHARE = {False: 1.0, True: 0.9}
SPINUP_S = 15.0
TIMEOUT_S = 300.0
KP_POS, KD_POS = 0.6, 1.4
KP_ATT, KD_ATT = 9.0, 5.0
# Vision filter (alpha-beta at the camera rate) and fix-loss handling.
ALPHA, BETA = 0.4, 0.08
# The docking axis comes from the tag's tilt, which a 1.5 m lever turns into
# decimetres of target motion; the station's attitude changes slowly, so the
# axis is smoothed hard (about 3 s at 15 fixes/s).
AXIS_ALPHA = 0.02
LOST_S = 3.0

A_ENU_NED = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
B_FLU_FRD = np.diag([1.0, -1.0, -1.0])


def qmat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def matq(R):
    w = np.sqrt(max(1e-12, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    if w > 0.1:
        return np.array([w, (R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w),
                         (R[1, 0] - R[0, 1]) / (4 * w)])
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = np.sqrt(max(1e-12, 1 + R[i, i] - R[j, j] - R[k, k])) * 2
    q = np.zeros(4)
    q[0] = (R[k, j] - R[j, k]) / s
    q[1 + i] = s / 4
    q[1 + j] = (R[j, i] + R[i, j]) / s
    q[1 + k] = (R[k, i] + R[i, k]) / s
    return q / np.linalg.norm(q)


def pd_wrench(e_p, e_v, q, w_body, q_ref, w_ref_world, f_extra=np.zeros(3)):
    """Body force and torque (FLU) from world position/velocity errors and an attitude target."""
    f_world = MASS * (KP_POS * e_p + KD_POS * e_v) + f_extra
    qi = qconj(q)
    tau = INERTIA * (KP_ATT * att_error(q, q_ref) + KD_ATT * (qrot(qi, w_ref_world) - w_body))
    return qrot(qi, f_world), tau + np.cross(w_body, INERTIA * w_body)


class Px4State:
    """Chaser's own state from PX4's EKF, as ENU world / FLU body."""

    def __init__(self, node, ns):
        self.s = None
        node.create_subscription(VehicleOdometry, f"/{ns}/fmu/out/vehicle_odometry", self._cb, QOS_OUT)

    def _cb(self, m):
        R = A_ENU_NED @ qmat(np.array(m.q, dtype=float)) @ B_FLU_FRD
        self.s = {"q": matq(R), "R": R, "v": A_ENU_NED @ np.array(m.velocity, dtype=float),
                  "w": B_FLU_FRD @ np.array(m.angular_velocity, dtype=float)}


class StationFilter:
    """Alpha-beta filter on the station: its position relative to the chaser (world axes)
    with its own velocity, and its yaw (unwrapped) with its spin rate. Between tag fixes
    it coasts, moving the relative position by the chaser's PX4 velocity."""

    def __init__(self):
        self.r = None
        self.v_station = np.zeros(3)
        self.psi = 0.0
        self.psidot = 0.0
        self.t = self.t_fix = None
        self.axis = None

    def predict(self, t, v_chaser):
        if self.r is None:
            return
        dt = t - self.t
        self.t = t
        self.r = self.r + (self.v_station - v_chaser) * dt
        self.psi += self.psidot * dt

    def update(self, t, r_meas, psi_meas, axis_meas, v_chaser):
        if self.r is None:
            self.r, self.psi, self.t, self.t_fix, self.axis = r_meas, psi_meas, t, t, axis_meas
            return
        self.predict(t, v_chaser)
        dt = max(1e-3, t - self.t_fix)
        res = r_meas - self.r
        self.r = self.r + ALPHA * res
        self.v_station = self.v_station + BETA / dt * res
        res_psi = wrap(psi_meas - self.psi)
        self.psi += ALPHA * res_psi
        self.psidot += BETA / dt * res_psi
        a = self.axis + AXIS_ALPHA * (axis_meas - self.axis)
        self.axis = a / np.linalg.norm(a)
        self.t_fix = t

    def attitude(self):
        """Station attitude (world) from the smoothed docking axis and the filtered yaw."""
        z = self.axis
        x = np.array([np.cos(self.psi), np.sin(self.psi), 0.0])
        x = x - x.dot(z) * z
        x /= np.linalg.norm(x)
        return np.column_stack([x, np.cross(z, x), z])

    def age(self, t):
        return 1e9 if self.t_fix is None else t - self.t_fix


class Mission(Node):
    def __init__(self, spin_deg, vision, log_path, hud_only=False):
        super().__init__("moonfall_dock")
        self.truth = Truth([CRAFT[k]["model"] for k in CRAFT])
        self.dock = Dock(self.truth.node)
        self.st = Px4Offboard(self, CRAFT["station"]["ns"], CRAFT["station"]["sysid"])
        self.ch = Px4Offboard(self, CRAFT["dreams"]["ns"], CRAFT["dreams"]["sysid"])
        self.vision = vision
        self.hud_only = hud_only
        from moonfall_vision import TagCamera
        self.cam = TagCamera()
        self.hud_pub = self.create_publisher(RosImage, "/dreams/hud/debug_image", 2)
        self.hud = {"mode": "hud only" if hud_only else ("vision" if vision else "truth"), "spin": spin_deg}
        self.create_timer(0.1, self.publish_hud)
        if vision:
            self.own = Px4State(self, CRAFT["dreams"]["ns"])
            self.filt = StationFilter()
            self.last_fix_t = None
        self.omega = np.radians(spin_deg)
        self.stage = "wait"
        self.t_stage = self.t0 = self.t_prev = None
        self.window = collections.deque()
        self.psi0 = self.psi_c0 = None
        self.psi_s = 0.0
        self.turns = 0.0
        self.d = HOLD_D
        self.quiet = False
        self.verdict = None
        self.attach_truth = None
        self.stamps = {}
        self.log = open(log_path, "w") if log_path else None
        self.done = threading.Event()
        self.create_timer(1.0 / RATE, self.tick)

    def go(self, stage, t):
        self.get_logger().info(f"t={t - self.t0:6.1f}s  {self.stage} -> {stage}  dock='{self.dock.state[:60]}'")
        self.stage, self.t_stage = stage, t
        self.window.clear()

    def every(self, key, t, period):
        if t - self.stamps.get(key, -1e9) >= period:
            self.stamps[key] = t
            return True
        return False

    def chaser_yaw_ref(self, t, target, spin):
        if self.stage in ("arm", "hold"):
            return self.psi_c0, np.zeros(3)
        if self.stage == "match":
            k = min(1.0, (t - self.t_stage) / SPINUP_S)
            s, ds = k * k * (3 - 2 * k), 6 * k * (1 - k) / SPINUP_S
            return (1 - s) * self.psi_c0 + s * target, np.array([0.0, 0.0, s * spin + ds * (target - self.psi_c0)])
        return target, np.array([0.0, 0.0, spin])

    def tick(self):
        ss, cs = self.truth.get("moonfall_station_0"), self.truth.get("moonfall_dreams_1")
        if ss is None or cs is None or self.st.status is None or self.ch.status is None or \
                (self.vision and self.own.s is None):
            for c in (self.st, self.ch):
                c.raw((0, 0, 0), (0, 0, 0))
            return
        t = ss["t"]
        if self.hud_only:
            self.t0 = self.t0 or t
            self.hud.update({"t": t - self.t0, "stage": "-", "d": float(np.linalg.norm(ss["p"] - cs["p"])),
                             "dock": self.dock.state})
            return
        if self.t0 is None:
            own_q = self.own.s["q"] if self.vision else cs["q"]
            self.t0, self.psi0, self.psi_c0 = t, yaw_of(ss["q"]), yaw_of(own_q)
            self.go("arm", t)
        dt = 0.0 if self.t_prev is None else max(0.0, t - self.t_prev)
        self.t_prev = t

        # Station (truth): hold the origin, docking axis radial, spinning at omega.
        spin = 0.0 if self.stage == "arm" else self.omega
        self.psi_s += spin * dt
        sb = qconj(ss["q"])
        f, tau = pd_wrench(-ss["p"], -ss["v"], ss["q"], qrot(sb, ss["w"]), qyaw(self.psi0 + self.psi_s),
                           np.array([0.0, 0.0, spin]), -cw_force(ss["p"], ss["v"]))
        self.st.wrench(f, tau)

        if self.stage == "arm":
            for c in (self.st, self.ch):
                if not (c.armed and c.offboard) and self.every(f"arm{c.sysid}", t, 0.5):
                    c.arm_offboard()
            ready = not self.vision or self.filt.r is not None
            if self.st.armed and self.ch.armed and ready and t - self.t_stage > 2.0:
                self.go("hold", t)

        # Chaser.
        nest_truth = ss["p"] + qrot(ss["q"], np.array([0.0, 0.0, -NEST_D]))
        e_truth = float(np.linalg.norm(cs["p"] - (nest_truth if self.stage in ("close", "latch", "docked")
                                                  else ss["p"] + qrot(ss["q"], np.array([0.0, 0.0, -self.d])))))
        ang_truth = float(np.linalg.norm(att_error(cs["q"], ss["q"])))
        if self.vision:
            est = self.vision_estimate(t)
            if est is None:
                self.ch.wrench(np.zeros(3), np.zeros(3))
                if t - self.t0 > 20.0:
                    self.finish(t, "no_tags")
                self.write_log(t, ss, cs, e_truth, ang_truth, None)
                return
            q_own, w_own_body, R_ws, r, rdot, psi_hat, psidot = est
            q_ws = matq(R_ws)
        else:
            q_own, w_own_body = cs["q"], qrot(qconj(cs["q"]), cs["w"])
            q_ws = ss["q"]
            r, rdot = ss["p"] - cs["p"], ss["v"] - cs["v"]
            psi_hat, psidot = self.psi0 + self.psi_s, spin
        axis_off = qrot(q_ws, np.array([0.0, 0.0, -self.d]))
        e_p = r + axis_off
        e_v = rdot + (qrot(q_ws, np.array([0.0, 0.0, CLOSE_SPEED])) if self.stage == "close" else 0.0)
        target = psi_hat - self.turns
        psi_c, w_c = self.chaser_yaw_ref(t, target, psidot if self.stage != "arm" else 0.0)
        if self.quiet:
            self.ch.wrench(np.zeros(3), np.zeros(3))
        else:
            extra = np.zeros(3) if self.vision else -cw_force(cs["p"], cs["v"])
            f, tau = pd_wrench(e_p, e_v, q_own, w_own_body, qyaw(psi_c), w_c, extra)
            self.ch.wrench(f, tau)

        nest_off = qrot(q_ws, np.array([0.0, 0.0, -NEST_D]))
        e_pos = float(np.linalg.norm(r + (nest_off if self.stage in ("close", "latch") else axis_off)))
        e_yaw = float(np.degrees(wrap(yaw_of(q_own) - yaw_of(q_ws))))
        e_ang = float(np.linalg.norm(att_error(q_own, q_ws)))
        rate_err = float(np.degrees(abs(qrot(q_own, w_own_body)[2] - psidot)))
        self.e = (e_pos, e_yaw, e_ang, rate_err)

        if self.stage in ("hold", "match"):
            ok = e_pos < 0.05 and (self.stage == "hold" or (abs(e_yaw) < 3.0 and rate_err < RATE_GATE[self.vision]))
            ok = ok and (self.stage == "hold" or t - self.t_stage > SPINUP_S)
            self.window.append((t, ok))
            while self.window and t - self.window[0][0] > SETTLE_S:
                self.window.popleft()
            full = t - self.t_stage > SETTLE_S
            share = sum(v for _, v in self.window) / max(1, len(self.window))
            if full and share >= SETTLE_SHARE[self.vision]:
                if self.stage == "hold":
                    # Whole turns between the station's unwrapped yaw and the chaser's,
                    # so the blend takes the short way round.
                    gap = psi_hat - self.psi_c0
                    self.turns = 2 * np.pi * np.round((gap - wrap(gap)) / (2 * np.pi))
                self.go("match" if self.stage == "hold" else "close", t)
        elif self.stage == "close":
            self.d = max(NEST_D, self.d - CLOSE_SPEED * dt)
            if self.vision and self.filt.age(t) > LOST_S and self.d > 0.35:
                self.d = HOLD_D
                self.go("hold", t)
            if self.d <= NEST_D:
                self.go("latch", t)
        elif self.stage == "latch":
            if e_pos < GATE_POS and e_ang < GATE_ANG and self.every("attach", t, 0.2):
                if self.attach_truth is None:
                    self.attach_truth = (round(e_truth, 4), round(float(np.degrees(ang_truth)), 2))
                    self.get_logger().info(f"ATTACH request: estimate {e_pos:.3f} m {np.degrees(e_ang):.1f} deg, "
                                           f"truth {e_truth:.3f} m {np.degrees(ang_truth):.1f} deg")
                self.dock.attach()
            if self.dock.state == "attached":
                self.quiet = True
                self.go("docked", t)
            elif t - self.t_stage > 30.0:
                self.finish(t, "no_latch")
        elif self.stage == "docked" and t - self.t_stage > 20.0:
            self.finish(t, "docked")
        if self.stage != "docked" and t - self.t0 > TIMEOUT_S:
            self.finish(t, "timeout")
        self.hud.update({"t": t - self.t0, "stage": self.stage, "d": self.d, "e_pos": e_pos, "e_truth": e_truth,
                         "e_yaw": e_yaw, "rate_err": rate_err, "force": self.ch.last[0], "torque": self.ch.last[1],
                         "dock": self.dock.state, "fix_age": self.filt.age(t) if self.vision else None})
        self.write_log(t, ss, cs, e_truth, ang_truth, self.e)

    def vision_estimate(self, t):
        own = self.own.s
        fix = self.cam.latest()
        v_c = own["v"]
        if fix is not None and fix["t"] != self.last_fix_t:
            self.last_fix_t = fix["t"]
            R_ws = own["R"] @ fix["R"]
            r_meas = own["R"] @ fix["p"]
            psi_meas = np.arctan2(R_ws[1, 0], R_ws[0, 0])
            if self.filt.r is not None:
                psi_meas = self.filt.psi + wrap(psi_meas - self.filt.psi)
            self.filt.update(fix["t"], r_meas, psi_meas, R_ws[:, 2], v_c)
        if self.filt.r is None:
            return None
        self.filt.predict(t, v_c)
        f = self.filt
        return own["q"], own["w"], f.attitude(), f.r, f.v_station - v_c, f.psi, f.psidot

    def publish_hud(self):
        from moonfall_hud import render
        ss, cs = self.truth.get("moonfall_station_0"), self.truth.get("moonfall_dreams_1")
        with self.cam.lock:
            gray, dets, fix = self.cam.last_gray, dict(getattr(self.cam, "last_dets", {})), self.cam.fix
        truth_rel = None
        if ss is not None and cs is not None:
            R_wb, R_ws = qmat(cs["q"]), qmat(ss["q"])
            truth_rel = (R_wb.T @ R_ws, R_wb.T @ (ss["p"] - cs["p"]))
        est = (fix["R"], fix["p"]) if fix is not None else None
        fresh = fix is not None and ss is not None and ss["t"] - fix["t"] < 0.5
        self.hud.update({"tags": fix["ids"] if fresh else [], "reproj": fix["err"] if fresh else None})
        if self.hud_only and fix is not None and ss is not None:
            self.hud["fix_age"] = ss["t"] - fix["t"]
        img = render(gray, dets, est if fresh else None, truth_rel, self.hud)
        msg = RosImage()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "moonfall_dreams_1/up_camera"
        msg.height, msg.width = img.shape[:2]
        msg.encoding, msg.step = "bgr8", img.shape[1] * 3
        # array('B') is stored as is; bytes would be copied element by element
        # (~0.3 s per frame here, holding the GIL and starving the control loop).
        msg.data = array.array("B", img.tobytes())
        self.hud_pub.publish(msg)

    def write_log(self, t, ss, cs, e_truth, ang_truth, e):
        if not (self.log and self.every("log", t, 0.1)):
            return
        row = {"t": round(t - self.t0, 2), "sim_t": round(t, 2), "stage": self.stage, "d": round(self.d, 3),
               "e_truth": round(e_truth, 4), "ang_truth_deg": round(float(np.degrees(ang_truth)), 2),
               "station_p": np.round(ss["p"], 3).tolist(), "chaser_p": np.round(cs["p"], 3).tolist(),
               "station_wz": round(float(ss["w"][2]), 4), "chaser_wz": round(float(cs["w"][2]), 4),
               "f_chaser": np.round(self.ch.last[0], 3).tolist(), "t_chaser": np.round(self.ch.last[1], 4).tolist(),
               "dock": self.dock.state[:20]}
        if e is not None:
            row.update({"e_pos": round(e[0], 4), "e_yaw": round(e[1], 2), "e_ang": round(e[2], 4),
                        "rate_err": round(e[3], 2)})
        # Raw tag fix next to truth, both as the station's pose in the chaser body (the
        # camera runs in every mode, so truth runs grade perception open loop).
        fix = self.cam.latest()
        R_rel = qmat(cs["q"]).T @ qmat(ss["q"])
        row.update({"truth_rel_p": np.round(qrot(qconj(cs["q"]), ss["p"] - cs["p"]), 4).tolist(),
                    "truth_rel_yaw": round(float(np.degrees(np.arctan2(R_rel[1, 0], R_rel[0, 0]))), 3)})
        if fix is not None:
            row.update({"fix_p": np.round(fix["p"], 4).tolist(), "fix_age_s": round(t - fix["t"], 3),
                        "fix_yaw": round(float(np.degrees(np.arctan2(fix["R"][1, 0], fix["R"][0, 0]))), 3),
                        "fix_tilt": round(float(np.degrees(np.arccos(np.clip(fix["R"][2, 2], -1, 1)))), 3),
                        "fix_ids": fix["ids"], "fix_err": round(fix["err"], 3)})
        if self.vision:
            row.update({"fix_age": round(self.filt.age(t), 2) if self.filt.r is not None else None,
                        "tags": fix["ids"] if fix else [], "reproj": round(fix["err"], 2) if fix else None,
                        "frames": self.cam.frames})
            if self.filt.r is not None:
                row.update({"r_est": np.round(self.filt.r, 4).tolist(),
                            "r_truth": np.round(ss["p"] - cs["p"], 4).tolist(),
                            "psidot_est": round(float(np.degrees(self.filt.psidot)), 3)})
        self.log.write(json.dumps(row) + "\n")

    def finish(self, t, verdict):
        if self.done.is_set():
            return
        self.get_logger().info(f"t={t - self.t0:6.1f}s  RESULT {verdict}  attach_truth={self.attach_truth}")
        self.verdict = verdict
        self.done.set()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--spin", type=float, default=10.0, help="station spin, deg/s (sign = direction)")
    ap.add_argument("--vision", action="store_true", help="chaser guides on the up camera's tags")
    ap.add_argument("--hud-only", action="store_true", help="publish the HUD image, fly nothing")
    ap.add_argument("--log", default="")
    args = ap.parse_args()
    # rclpy's own SIGTERM handler shuts the context down and leaves this thread waiting
    # forever, so a killed run (abort, timeout) kept its process; stop through done instead.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    m = Mission(args.spin, args.vision, args.log, hud_only=args.hud_only)

    def stop(signum, _frame):
        if not m.done.is_set():
            m.verdict = f"stopped-{signal.Signals(signum).name}"
            m.done.set()

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    threading.Thread(target=rclpy.spin, args=(m,), daemon=True).start()
    while not m.done.wait(0.5):
        pass
    for c in (m.st, m.ch):
        c.disarm()
    time.sleep(0.5)
    if m.log:
        m.log.close()
    print("RESULT", m.verdict, m.attach_truth, flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
