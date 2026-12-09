#!/usr/bin/env python3
"""moonfall-dreams axial docking in lunar orbit.

The station holds the reference-orbit origin, docking axis radial (belly port
toward the Moon), and spins about that axis. The chaser starts about 10 m
behind it on the V-bar, at the hold depth, flies in under it, and then, like the
Endurance docking in Interstellar, matches the spin and closes along the axis
until the latch welds it into the belly port.

    seek      (vision) fly toward a coarse prior of the station (ground tracking,
              1-2 m off) and wait at a stand-off for the side tag to come round
    approach  close along the V-bar line on the forward camera's sightings of
              side tag 13, once per spin turn; the carrot advances only while a
              sighting is fresh and holds in between (coasting on PX4)
    handover  from 1.8 m out (station 40 deg up), creep on across the band
              (station 47-58 deg up) that neither camera covers, coasting on
              PX4 for up to COAST_S after the last fix, until the up camera locks.
              The chaser stays level: pitching it corrupts PX4's heading here
              (pitch_probe.py: 28 deg of pitch moved EKF yaw by 27 deg)
    transfer  slide in under the station on the up camera
    hold      both craft settle; the chaser sits HOLD_D below the port, not spinning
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

usage: moonfall_dock.py [--spin DEG_S] [--vision] [--no-approach] [--seed N] [--hud-only] [--log FILE]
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
from rclpy.executors import SingleThreadedExecutor
from px4_msgs.msg import VehicleOdometry
from sensor_msgs.msg import Image as RosImage

from moonfall_common import (CRAFT, INERTIA, MASS, QOS_OUT, Dock, Px4Offboard, Truth, att_error, cw_force,
                             SigmaDelta, FLOOR, qconj, qrot, qyaw, wrap, yaw_of)
import moonfall_stack as stack
from gz.msgs10.actuators_pb2 import Actuators

RATE = 50.0
HOLD_D = 1.5
NEST_D = 0.17
CLOSE_SPEED = 0.04
GATE_POS = 0.04
GATE_ANG = np.radians(5.0)
SETTLE_S = 5.0
# Spin-rate match gate, deg/s; on vision the station's rate is a filtered camera derivative.
# At high spin the rate and yaw gates are a share of the spin instead: both errors scale
# with it (at 200 deg/s on vision, rate error median 1.8-2.5 deg/s and yaw p90 4 deg, so the
# fixed 2 deg/s and 3 deg never passed 90% of a 5 s window and the run timed out in match).
RATE_GATE = {False: 1.0, True: 2.0}
RATE_GATE_FRAC = 0.02
YAW_GATE = 3.0
YAW_GATE_FRAC = 0.025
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
# Blind in the latch for longer than this, back out to re-acquire the tags: a
# coasted estimate drifts a centimetre or two a second (14.5 cm after 8 s).
LATCH_BLIND_S = 4.0
LATCH_BACKOFF_D = 0.30
# Approach (station frame: the hold point is HOLD_D down the axis; the path is
# the horizontal line through it toward the station).
APPROACH_SPEED = 0.25
RHO_HANDOVER = HOLD_D / np.tan(np.radians(40.0))
COAST_S = 8.0
HANDOVER_S = 40.0
SEEK_RANGES = (6.0, 4.5, 3.5)
PRIOR_ERR = (1.0, 2.0)
LOCK_HITS, LOCK_WINDOW = 3, 1.0
FRESH_S = 1.0
APPROACH_LOST_S = 90.0
APPROACH_TIMEOUT_S = 360.0
E_CLIP = 0.3
APPROACH_STAGES = ("arm", "seek", "approach", "handover", "transfer")
# The station holds its own position, so its velocity is only learned from the
# up camera (centimetre fixes at 1-2 m), and capped; far forward-camera fixes
# (decimetres at 10 m) taught it the chaser's own velocity, so coasting froze.
V_STATION_MAX = 0.05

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
                  "w": B_FLU_FRD @ np.array(m.angular_velocity, dtype=float),
                  "p": A_ENU_NED @ np.array(m.position, dtype=float), "reset": m.reset_counter,
                  "ned": m.pose_frame == m.POSE_FRAME_NED and m.velocity_frame == m.VELOCITY_FRAME_NED,
                  "received": time.monotonic()}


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
        self.locked = False

    def seed(self, t, r_prior):
        """A coarse prior before any sighting: position only, docking axis radial."""
        self.r, self.t, self.axis = np.array(r_prior, dtype=float), t, np.array([0.0, 0.0, 1.0])

    def predict(self, t, v_chaser):
        if self.r is None:
            return
        dt = max(0.0, t - self.t)
        self.t = max(t, self.t)
        self.r = self.r + (self.v_station - v_chaser) * dt
        self.psi += self.psidot * dt

    def update(self, t, r_meas, psi_meas, axis_meas, v_chaser, learn_v=True):
        if not self.locked:
            self.r, self.psi, self.t, self.t_fix, self.axis = r_meas, psi_meas, t, t, axis_meas
            self.v_station, self.psidot, self.locked = np.zeros(3), 0.0, True
            return
        self.predict(t, v_chaser)
        dt = max(1e-3, t - self.t_fix)
        res = r_meas - self.r
        self.r = self.r + ALPHA * res
        if learn_v:
            v = self.v_station + BETA / dt * res
            self.v_station = v * min(1.0, V_STATION_MAX / max(np.linalg.norm(v), 1e-9))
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
    def __init__(self, spin_deg, vision, log_path, hud_only=False, approach=True, seed=None,
                 dither=False, gate_pos=GATE_POS, latch_blind=LATCH_BLIND_S, post_dock=None):
        super().__init__("moonfall_dock")
        self.truth = Truth([CRAFT[k]["model"] for k in CRAFT])
        self.dock = Dock(self.truth.node)
        self.post_delta = None if post_dock is None else np.array([post_dock[0], 0., post_dock[1]])
        self.post_log = {}
        self.tag_station = collections.deque()
        self.nozzles = {}
        if self.post_delta is not None:
            for role, craft in CRAFT.items():
                def sample(msg, role=role):
                    if len(msg.velocity) == 16:
                        self.nozzles[role] = (time.monotonic(), np.array(msg.velocity))
                self.truth.node.subscribe(Actuators, f"/model/{craft['model']}/thrusters", sample)
        self.st = Px4Offboard(self, CRAFT["station"]["ns"], CRAFT["station"]["sysid"])
        self.ch = Px4Offboard(self, CRAFT["dreams"]["ns"], CRAFT["dreams"]["sysid"], dither=dither)
        self.vision = vision
        self.hud_only = hud_only
        self.dither, self.gate_pos, self.latch_blind = dither, gate_pos, latch_blind
        from moonfall_vision import FWD, UP, TagCamera
        self.cam = TagCamera(UP)
        self.fwd = TagCamera(FWD)
        self.approach = approach
        self.rng = np.random.default_rng(seed)
        self.prior_err = None
        self.rho = self.u_h = self.psi_app = None
        self.advance = 0.0
        self.seek_k = 0
        self.t_wait = None
        self.hits = collections.deque()
        self.up_hits = collections.deque()
        self.last_fix_t = {"up": None, "fwd": None}
        self.rejects = 0
        self.relocked = False
        self.t_dock0 = None
        self.hud_pub = self.create_publisher(RosImage, "/dreams/hud/debug_image", 2)
        self.hud = {"mode": "hud only" if hud_only else ("vision" if vision else "truth"), "spin": spin_deg}
        self.create_timer(0.1, self.publish_hud)
        if vision:
            self.own = Px4State(self, CRAFT["dreams"]["ns"])
            self.filt = StationFilter()
        self.omega = np.radians(spin_deg)
        self.rate_gate = max(RATE_GATE[vision], RATE_GATE_FRAC * abs(spin_deg))
        self.yaw_gate = max(YAW_GATE, YAW_GATE_FRAC * abs(spin_deg))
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
        self.pending_attach = None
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
        if self.done.is_set():
            return
        ss, cs = self.truth.get("moonfall_station_0"), self.truth.get("moonfall_dreams_1")
        if ss is None or cs is None or self.st.status is None or self.ch.status is None or \
                (self.vision and self.own.s is None):
            if not self.hud_only:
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
            if self.approach:
                r0 = ss["p"] - cs["p"]
                if self.vision:
                    d = self.rng.normal(size=3)
                    self.prior_err = d / np.linalg.norm(d) * self.rng.uniform(*PRIOR_ERR)
                    r0 = r0 + self.prior_err
                    self.filt.seed(t, r0)
                r_h = r0 - r0[2] * np.array([0.0, 0.0, 1.0])
                self.rho = float(np.linalg.norm(r_h))
                self.u_h = r_h / self.rho
                self.psi_app = float(np.arctan2(self.u_h[1], self.u_h[0]))
            else:
                self.t_dock0 = t
            self.go("arm", t)
        dt = 0.0 if self.t_prev is None else max(0.0, t - self.t_prev)
        self.t_prev = t

        if self.stage in ("despin", "translate", "settle"):
            self.post_tick(t, ss, cs)
            return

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
                self.go(("seek" if self.vision else "approach") if self.approach else "hold", t)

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
            if self.post_delta is not None and self.stage in ("hold", "match", "close", "latch"):
                own = self.own.s
                if self.tag_station and own["reset"] != self.tag_station[-1][1]:
                    self.tag_station.clear()
                while self.tag_station and t - self.tag_station[0][0] > 15.:
                    self.tag_station.popleft()
                if (own["ned"] and np.isfinite(own["p"]).all() and self.filt.locked and
                    self.filt.age(t) < .15 and self.every("tag_station", t, .12)):
                    self.tag_station.append((t, own["reset"], own["p"] + r))
        else:
            q_own, w_own_body = cs["q"], qrot(qconj(cs["q"]), cs["w"])
            q_ws = ss["q"]
            r, rdot = ss["p"] - cs["p"], ss["v"] - cs["v"]
            psi_hat, psidot = self.psi0 + self.psi_s, spin
        axis_off = qrot(q_ws, np.array([0.0, 0.0, -self.d]))
        extra = np.zeros(3) if self.vision else -cw_force(cs["p"], cs["v"])
        if self.approach and self.stage in APPROACH_STAGES:
            e_p = self.approach_step(t, dt, r, axis_off)
            e_v = rdot + APPROACH_SPEED * self.advance * self.u_h
            n = float(np.linalg.norm(e_p))
            e_p_c = e_p * min(1.0, E_CLIP / max(n, 1e-9))
            f, tau = pd_wrench(e_p_c, e_v, q_own, w_own_body, qyaw(self.psi_app), np.zeros(3), extra)
            self.ch.wrench(f, tau)
            self.e = (n, 0.0, 0.0, 0.0)
            self.hud.update({"t": t - self.t0, "stage": self.stage, "d": self.d, "e_pos": n,
                             "e_truth": e_truth, "range": float(np.linalg.norm(r)), "force": self.ch.last[0],
                             "torque": self.ch.last[1], "dock": self.dock.state,
                             "fix_age": self.fix_age(t) if self.vision else None})
            if self.stage != "arm" and t - self.t0 > APPROACH_TIMEOUT_S:
                self.finish(t, "approach_timeout")
            self.write_log(t, ss, cs, e_truth, ang_truth, self.e)
            return
        if self.t_dock0 is None:
            self.t_dock0 = t
        e_p = r + axis_off
        e_v = rdot + (qrot(q_ws, np.array([0.0, 0.0, CLOSE_SPEED])) if self.stage == "close" else 0.0)
        target = psi_hat - self.turns
        psi_c, w_c = self.chaser_yaw_ref(t, target, psidot if self.stage != "arm" else 0.0)
        if self.quiet:
            self.ch.wrench(np.zeros(3), np.zeros(3))
        else:
            f, tau = pd_wrench(e_p, e_v, q_own, w_own_body, qyaw(psi_c), w_c, extra)
            self.ch.wrench(f, tau)

        nest_off = qrot(q_ws, np.array([0.0, 0.0, -NEST_D]))
        e_pos = float(np.linalg.norm(r + (nest_off if self.stage in ("close", "latch") else axis_off)))
        e_yaw = float(np.degrees(wrap(yaw_of(q_own) - yaw_of(q_ws))))
        e_ang = float(np.linalg.norm(att_error(q_own, q_ws)))
        rate_err = float(np.degrees(abs(qrot(q_own, w_own_body)[2] - psidot)))
        self.e = (e_pos, e_yaw, e_ang, rate_err)

        if self.stage in ("hold", "match"):
            ok = e_pos < 0.05 and (self.stage == "hold" or (abs(e_yaw) < self.yaw_gate and rate_err < self.rate_gate))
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
            if self.vision and self.filt.age(t) > self.latch_blind and self.dock.state != "attached":
                self.get_logger().info(f"blind {self.filt.age(t):.1f} s in the latch; backing out to "
                                       f"{LATCH_BACKOFF_D:.2f} m to re-acquire the tags")
                self.d = LATCH_BACKOFF_D
                self.backoffs = getattr(self, "backoffs", 0) + 1
                self.go("close", t)
            elif (self.dock.state != "attached" and e_pos < self.gate_pos and e_ang < GATE_ANG
                  and self.every("attach", t, 0.2)):
                if self.pending_attach is None:
                    self.get_logger().info(f"ATTACH request: estimate {e_pos:.3f} m {np.degrees(e_ang):.1f} deg, "
                                           f"truth {e_truth:.3f} m {np.degrees(ang_truth):.1f} deg")
                self.pending_attach = (round(e_truth, 4), round(float(np.degrees(ang_truth)), 2))
                self.dock.attach()
            if self.dock.state == "attached":
                self.attach_truth = self.pending_attach
                if self.post_delta is None:
                    self.quiet = True
                    self.go("docked", t)
                else:
                    self.st.wrench(np.zeros(3), np.zeros(3))
                    self.ch.wrench(np.zeros(3), np.zeros(3))
                    self.ch.dither = SigmaDelta(FLOOR)
                    self.post_t0 = t
                    self.post_p0 = self.ok_since = None
                    self.capture_nav = None
                    if self.vision and len(self.tag_station) >= 8 and t - self.tag_station[-1][0] < 4.:
                        # The station held position before contact. Multiple fused tag/PX4
                        # sightings locate it in the chaser's local frame without relying
                        # on an instantaneous GPS sample during the snap into the nest.
                        station_p = np.median([s[2] for s in self.tag_station], axis=0)
                        self.capture_nav = station_p + self.own.s["R"] @ (stack.ARM - stack.OFFSETS[1])
                    self.post_truth0 = self.true_center(ss, cs)[0]
                    self.go("despin", t)
            elif t - self.t_stage > 30.0:
                self.finish(t, "no_latch")
        elif self.stage == "docked" and t - self.t_stage > 20.0:
            self.finish(t, "docked")
        if self.stage not in ("docked", "despin") and t - self.t_dock0 > TIMEOUT_S:
            self.finish(t, "timeout")
        self.hud.update({"t": t - self.t0, "stage": self.stage, "d": self.d, "e_pos": e_pos, "e_truth": e_truth,
                         "range": None,
                         "e_yaw": e_yaw, "rate_err": rate_err, "force": self.ch.last[0], "torque": self.ch.last[1],
                         "dock": self.dock.state, "fix_age": self.filt.age(t) if self.vision else None})
        self.write_log(t, ss, cs, e_truth, ang_truth, self.e)

    @staticmethod
    def true_center(ss, cs):
        # Use both base links + the two small camera masses. Independent of chaser navigation.
        R = qmat(cs["q"])
        camera_offset = R @ (stack.MASSES[2:] @ stack.OFFSETS[2:])
        return ((2.*ss["p"] + 2.02*cs["p"] + camera_offset) / stack.MASS,
                (2.*ss["v"] + 2.02*cs["v"] + np.cross(cs["w"], camera_offset)) / stack.MASS)

    def post_tick(self, t, ss, cs):
        zero = np.zeros(3)
        self.st.wrench(zero, zero)

        def stop(why):
            self.ch.raw(zero, zero)
            self.finish(t, why)

        now = time.monotonic()
        if self.dock.state != "attached" or now - self.dock.received > 1.5:
            return stop("latch_lost")
        if not (self.ch.armed and self.ch.offboard):
            return stop("chaser_offboard_lost")
        if t - self.post_t0 > 180.:
            return stop("post_timeout")
        packets = self.nozzles.copy()
        measured = {role: (float(np.abs(f).sum()) if now - stamp < 1. else None)
                    for role, (stamp, f) in packets.items()}
        if t - self.post_t0 > 1. and (measured.get("station") is None or measured.get("dreams") is None):
            return stop("no_thruster_telemetry")
        if t - self.post_t0 > 1. and measured["station"] > 1e-6:
            return stop("station_not_passive")
        if self.vision:
            own = self.own.s
            q, R, w = own["q"], own["R"], own["w"]
            if now - own["received"] > .8:
                return stop("stack_nav_stale")
            if not own["ned"] or not all(np.isfinite(own[k]).all() for k in ("p", "v", "q", "w")):
                return stop("stack_nav_invalid")
            p, v = stack.center(own["p"], own["v"], R, w)
            if self.post_p0 is None:
                self.stack_odom = stack.StackOdometry(p, v, own["reset"])
                self.odom_t = t
            body_force = stack.nozzle_force(packets["dreams"][1]) if measured.get("dreams") is not None else zero
            p, v = self.stack_odom.update(t - self.odom_t, p, v, own["reset"], R @ body_force / stack.MASS)
            self.odom_t = t
        else:
            q = cs["q"]
            R = qmat(q)
            w = R.T @ cs["w"]
            p, v = stack.center(cs["p"], cs["v"], R, w)
        if self.post_p0 is None:
            self.post_p0 = self.capture_nav.copy() if self.capture_nav is not None else p.copy()
        offset = p - self.post_p0
        err = float(np.linalg.norm(self.post_delta - offset))
        speed, rate = float(np.linalg.norm(v)), float(np.degrees(np.linalg.norm(w)))
        truth_p, truth_v = self.true_center(ss, cs)
        disp = truth_p - self.post_truth0
        terr = float(np.linalg.norm(self.post_delta - disp))
        tspeed = float(np.linalg.norm(truth_v))
        trate = float(np.degrees(max(np.linalg.norm(ss["w"]), np.linalg.norm(cs["w"]))))
        self.post_log = {"post_pos_err": err, "post_speed": speed, "post_rate_dps": rate,
                         "post_truth_err": terr, "post_truth_speed": tspeed, "post_truth_rate_dps": trate,
                         "post_displacement": disp.round(5).tolist(), "post_nav_displacement": offset.round(5).tolist(),
                         "station_nozzles_N": measured.get("station"), "chaser_nozzles_N": measured.get("dreams")}
        if self.vision:
            self.post_log["post_ekf_reset"] = own["reset"]
            self.post_log["post_anchor_samples"] = len(self.tag_station) if self.capture_nav is not None else 0
        if self.stage == "despin":
            # Rate damping only; no yaw target to unwind and no position step during capture.
            f, tau = stack.wrench(R, w, zero, zero)
            self.ok_since = (t if self.ok_since is None else self.ok_since) if rate < 1. else None
            if self.ok_since is not None and t - self.ok_since >= 1.:
                self.post_q = q.copy()
                self.post_from = offset.copy()
                self.post_move_t = t
                self.ok_since = None
                self.go("translate", t)
        else:
            pref, vref, aref, arrived = stack.reference(self.post_delta - self.post_from, t - self.post_move_t)
            force = stack.MASS * (aref + .8*(self.post_from + pref - offset) + 1.7*(vref - v))
            f, tau = stack.wrench(R, w, att_error(q, self.post_q), force)
            if arrived and self.stage == "translate":
                self.go("settle", t)
            if self.stage == "settle":
                # Truth independently grades physical arrival; it is never used to steer vision mode.
                ok = stack.within_gate(terr, tspeed, trate) and stack.within_gate(err, speed, rate)
                self.ok_since = (t if self.ok_since is None else self.ok_since) if ok else None
                if self.ok_since is not None and t - self.ok_since >= stack.DWELL:
                    self.finish(t, "translated")
        self.ch.wrench(f, tau)
        self.hud.update({"t": t - self.t0, "stage": self.stage, "d": NEST_D, "e_pos": err,
                         "e_truth": terr, "post": self.post_log, "force": self.ch.last[0],
                         "torque": self.ch.last[1], "dock": self.dock.state})
        self.write_log(t, ss, cs, float(np.linalg.norm(cs["p"] - ss["p"] + qmat(ss["q"])[:, 2]*NEST_D)),
                       np.linalg.norm(att_error(cs["q"], ss["q"])), None)

    def approach_step(self, t, dt, r, axis_off):
        """Error to the carrot on the approach line; sets the carrot speed, and moves
        through seek -> approach -> handover -> transfer -> hold."""
        z = np.array([0.0, 0.0, 1.0])
        e_p = r + axis_off - self.rho * self.u_h
        n = float(np.linalg.norm(e_p))
        self.advance, floor = 0.0, 0.0
        if self.relocked and self.stage != "seek":
            # The estimate jumped (a relock): carry the carrot to where the chaser now is.
            self.relocked = False
            r_h = r - r.dot(z) * z
            self.rho = float(np.linalg.norm(r_h))
            self.get_logger().info(f"relocked at {np.linalg.norm(r):.2f} m; carrot to {self.rho:.2f} m")
            e_p = r + axis_off - self.rho * self.u_h
            n = float(np.linalg.norm(e_p))
        if self.stage == "seek":
            floor = SEEK_RANGES[self.seek_k]
            if self.rho > floor:
                self.advance = 1.0
            else:
                self.t_wait = self.t_wait or t
                turn = 360.0 / max(1.0, abs(np.degrees(self.omega)))
                if t - self.t_wait > 1.25 * turn:
                    if self.seek_k + 1 < len(SEEK_RANGES):
                        self.seek_k, self.t_wait = self.seek_k + 1, None
                        self.get_logger().info(f"no sighting in a turn at {floor:.1f} m; "
                                               f"moving in to {SEEK_RANGES[self.seek_k]:.1f} m")
                    else:
                        self.finish(t, "no_tags")
            if self.filt.locked:
                self.relocked = False
                # Re-anchor the line on the sighted station: the prior was 1-2 m off.
                r_h = r - r.dot(z) * z
                self.rho = float(np.linalg.norm(r_h))
                self.u_h = r_h / self.rho
                self.psi_app = float(np.arctan2(self.u_h[1], self.u_h[0]))
                self.get_logger().info(f"side tag locked at {np.linalg.norm(r):.2f} m "
                                       f"(prior was {np.linalg.norm(self.prior_err):.2f} m off)")
                self.go("approach", t)
                return r + axis_off - self.rho * self.u_h
        elif self.stage == "approach":
            floor = RHO_HANDOVER
            age = self.filt.age(t) if self.vision else 0.0
            if age > APPROACH_LOST_S:
                self.finish(t, "lost")
            if age < FRESH_S and self.rho > floor:
                self.advance = 1.0
            if self.rho <= floor and n < 0.15:
                self.go("handover", t)
        elif self.stage == "handover":
            age = self.filt.age(t) if self.vision else 0.0
            if age < COAST_S and self.rho > 0.0:
                self.advance = 0.5
            seen = self.up_age(t) < FRESH_S and len(self.up_hits) >= LOCK_HITS if self.vision else \
                self.rho < HOLD_D / np.tan(np.radians(58.0))
            if seen:
                self.go("transfer", t)
            elif t - self.t_stage > HANDOVER_S:
                self.finish(t, "no_handover")
        elif self.stage == "transfer":
            if (not self.vision or self.up_age(t) < FRESH_S) and self.rho > 0.0:
                self.advance = 0.5
            if self.rho <= 0.0 and n < 0.1:
                self.psi_c0 = self.psi_app
                self.go("hold", t)
        self.rho = max(floor, self.rho - APPROACH_SPEED * self.advance * dt)
        return r + axis_off - self.rho * self.u_h

    def up_age(self, t):
        return 1e9 if not self.up_hits else t - self.up_hits[-1]

    def fix_age(self, t):
        return self.filt.age(t) if self.filt.locked else None

    def vision_estimate(self, t):
        own = self.own.s
        v_c = own["v"]
        hint = own["R"].T @ np.array([0.0, 0.0, 1.0])
        fixes = []
        for cam in (self.fwd, self.cam):
            cam.z_hint = hint
            fix = cam.latest()
            if fix is not None and fix["t"] != self.last_fix_t[fix["cam"]]:
                self.last_fix_t[fix["cam"]] = fix["t"]
                fixes.append(fix)
        for fix in sorted(fixes, key=lambda f: f["t"]):
            R_ws = own["R"] @ fix["R"]
            r_meas = own["R"] @ fix["p"]
            psi_meas = np.arctan2(R_ws[1, 0], R_ws[0, 0])
            if not self.filt.locked:
                # A first lock needs LOCK_HITS fixes inside LOCK_WINDOW, as the Kiwanis rendezvous.
                self.hits.append(fix["t"])
                while self.hits and fix["t"] - self.hits[0] > LOCK_WINDOW:
                    self.hits.popleft()
                if len(self.hits) < LOCK_HITS:
                    continue
                self.relocked = True
            else:
                self.filt.predict(fix["t"], v_c)
                if np.linalg.norm(r_meas - self.filt.r) > 0.5 + 0.1 * np.linalg.norm(self.filt.r):
                    self.rejects += 1
                    self.reject_run = getattr(self, "reject_run", 0) + 1
                    if self.reject_run > 15:
                        self.get_logger().info("15 fixes in a row off the estimate; relocking")
                        self.filt.locked, self.reject_run = False, 0
                        self.hits.clear()
                    continue
                self.reject_run = 0
                psi_meas = self.filt.psi + wrap(psi_meas - self.filt.psi)
            if fix["cam"] == "up":
                self.up_hits.append(fix["t"])
                while self.up_hits and fix["t"] - self.up_hits[0] > LOCK_WINDOW:
                    self.up_hits.popleft()
            self.filt.update(fix["t"], r_meas, psi_meas, R_ws[:, 2], v_c, learn_v=fix["cam"] == "up")
        if self.filt.r is None:
            return None
        self.filt.predict(t, v_c)
        f = self.filt
        return own["q"], own["w"], f.attitude(), f.r, f.v_station - v_c, f.psi, f.psidot

    def hud_camera(self, ss, cs):
        """The forward camera until the hand-over (or, HUD only, while the station is far), else the up one."""
        if self.hud_only:
            far = ss is not None and cs is not None and np.linalg.norm(ss["p"] - cs["p"]) > 2.5
            return self.fwd if far else self.cam
        return self.fwd if self.approach and self.stage in ("wait", "arm", "seek", "approach") else self.cam

    def publish_hud(self):
        from moonfall_hud import render
        ss, cs = self.truth.get("moonfall_station_0"), self.truth.get("moonfall_dreams_1")
        cam = self.hud_camera(ss, cs)
        with cam.lock:
            gray, dets, fix = cam.last_gray, dict(getattr(cam, "last_dets", {})), cam.fix
        truth_rel = None
        if ss is not None and cs is not None:
            R_wb, R_ws = qmat(cs["q"]), qmat(ss["q"])
            truth_rel = (R_wb.T @ R_ws, R_wb.T @ (ss["p"] - cs["p"]))
        est = (fix["R"], fix["p"]) if fix is not None else None
        fresh = fix is not None and ss is not None and ss["t"] - fix["t"] < 0.5
        self.hud.update({"tags": fix["ids"] if fresh else [], "reproj": fix["err"] if fresh else None})
        if self.hud_only and fix is not None and ss is not None:
            self.hud["fix_age"] = ss["t"] - fix["t"]
        img = render(gray, dets, est if fresh else None, truth_rel, self.hud, cam.cam)
        msg = RosImage()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = f"moonfall_dreams_1/{cam.cam.sensor}"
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
        row.update(self.post_log)
        if e is not None:
            row.update({"e_pos": round(e[0], 4), "e_yaw": round(e[1], 2), "e_ang": round(e[2], 4),
                        "rate_err": round(e[3], 2)})
        # Raw tag fix next to truth, both as the station's pose in the chaser body (the
        # camera runs in every mode, so truth runs grade perception open loop).
        fix = self.cam.latest()
        R_rel = qmat(cs["q"]).T @ qmat(ss["q"])
        row.update({"truth_rel_p": np.round(qrot(qconj(cs["q"]), ss["p"] - cs["p"]), 4).tolist(),
                    "truth_rel_yaw": round(float(np.degrees(np.arctan2(R_rel[1, 0], R_rel[0, 0]))), 3)})
        ffix = self.fwd.latest()
        if ffix is not None:
            row.update({"fwd_fix_p": np.round(ffix["p"], 4).tolist(), "fwd_fix_age_s": round(t - ffix["t"], 3),
                        "fwd_fix_ids": ffix["ids"], "fwd_fix_err": round(ffix["err"], 3)})
        if self.approach and self.rho is not None:
            row["rho"] = round(self.rho, 3)
        if self.prior_err is not None and self.every("prior", t, 1e9):
            row["prior_err"] = np.round(self.prior_err, 3).tolist()
        if fix is not None:
            row.update({"fix_p": np.round(fix["p"], 4).tolist(), "fix_age_s": round(t - fix["t"], 3),
                        "fix_yaw": round(float(np.degrees(np.arctan2(fix["R"][1, 0], fix["R"][0, 0]))), 3),
                        "fix_tilt": round(float(np.degrees(np.arccos(np.clip(fix["R"][2, 2], -1, 1)))), 3),
                        "fix_ids": fix["ids"], "fix_err": round(fix["err"], 3)})
        if self.vision:
            row.update({"fix_age": round(self.filt.age(t), 2) if self.filt.locked else None,
                        "tags": fix["ids"] if fix else [], "reproj": round(fix["err"], 2) if fix else None,
                        "frames": self.cam.frames, "fwd_frames": self.fwd.frames, "locked": self.filt.locked,
                        "rejects": self.rejects})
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
    ap.add_argument("--no-approach", action="store_true", help="start at the hold point (chaser spawned there)")
    ap.add_argument("--seed", type=int, default=None, help="seed for the prior's error")
    ap.add_argument("--post-dock", type=float, nargs=2, metavar=("FORWARD_M", "UP_M"),
                    help="after latch, de-spin then translate the stack by these LVLH offsets")
    ap.add_argument("--hud-only", action="store_true", help="publish the HUD image, fly nothing")
    ap.add_argument("--log", default="")
    ap.add_argument("--dither", action="store_true", help="sigma-delta small commands under PX4's motor floor")
    ap.add_argument("--gate-pos", type=float, default=GATE_POS, help="latch gate on the estimated error, m")
    ap.add_argument("--latch-blind", type=float, default=LATCH_BLIND_S,
                    help="back out of the latch after this long without a fix, s")
    args = ap.parse_args()
    if args.post_dock and not all(np.isfinite(x) and x >= 0. for x in args.post_dock):
        ap.error("post-dock distances must be finite and nonnegative")
    # rclpy's own SIGTERM handler shuts the context down and leaves this thread waiting
    # forever, so a killed run (abort, timeout) kept its process; stop through done instead.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    m = Mission(args.spin, args.vision, args.log, hud_only=args.hud_only, approach=not args.no_approach,
                seed=args.seed, dither=args.dither, gate_pos=args.gate_pos, latch_blind=args.latch_blind,
                post_dock=args.post_dock)

    def stop(signum, _frame):
        if not m.done.is_set():
            m.verdict = f"stopped-{signal.Signals(signum).name}"
            m.done.set()

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    executor = SingleThreadedExecutor()
    executor.add_node(m)
    try:
        while not m.done.is_set():
            executor.spin_once(timeout_sec=.2)
    finally:
        if not m.hud_only:
            for c in (m.st, m.ch):
                c.raw((0, 0, 0), (0, 0, 0))
                c.disarm()
            time.sleep(.5)
        executor.shutdown()
        for camera in (m.cam, m.fwd):
            camera.close()
        for topic in m.truth.node.subscribed_topics():
            m.truth.node.unsubscribe(topic)
        if m.log:
            m.log.close()
        m.destroy_node()
        rclpy.shutdown()
    print("RESULT", m.verdict, m.attach_truth, flush=True)


if __name__ == "__main__":
    main()
