#!/usr/bin/env python3
"""moonfall-dreams axial docking in lunar orbit, on ground truth.

The station holds the reference-orbit origin, docking axis radial (belly port
toward the Moon), and spins about that axis. The chaser starts on the axis
below it and, like the Endurance docking in Interstellar, matches the spin and
closes along the axis until the latch welds it into the belly port.

    hold    both craft settle; the chaser sits HOLD_D below the port, not spinning
    match   the chaser spins up to the station's rate and phase
    close   the stand-off shrinks at CLOSE_SPEED to the nest
    latch   inside the gate, the chaser asks the LinkAttacher to weld
    docked  the chaser goes quiet; the station keeps the stack spinning

Each craft runs a position PD and an attitude PD and cancels the
Clohessy-Wiltshire force its dynamics plugin applies, so the guidance is the
same as in free space; orbit shows up only through what is left unmodelled.

usage: moonfall_dock.py [--spin DEG_S] [--log FILE]
"""
import argparse
import json
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node

from moonfall_common import (CRAFT, INERTIA, MASS, Dock, Px4Offboard, Truth, att_error, cw_force,
                             qconj, qrot, qyaw, wrap, yaw_of)

RATE = 50.0
HOLD_D = 1.5
NEST_D = 0.17
CLOSE_SPEED = 0.04
GATE_POS = 0.04
GATE_ANG = np.radians(5.0)
SETTLE_S = 5.0
SPINUP_S = 15.0
TIMEOUT_S = 300.0
KP_POS, KD_POS = 0.6, 1.4
KP_ATT, KD_ATT = 9.0, 5.0


class Craft:
    def __init__(self, node, truth, key):
        c = CRAFT[key]
        self.model = c["model"]
        self.truth = truth
        self.px4 = Px4Offboard(node, c["ns"], c["sysid"])
        self.quiet = False

    def state(self):
        return self.truth.get(self.model)

    def control(self, p_ref, v_ref, q_ref, w_ref):
        s = self.state()
        if self.quiet:
            self.px4.wrench(np.zeros(3), np.zeros(3))
            return s
        a = KP_POS * (p_ref - s["p"]) + KD_POS * (v_ref - s["v"])
        f_world = MASS * a - cw_force(s["p"], s["v"])
        qi = qconj(s["q"])
        f_body = qrot(qi, f_world)
        w_body = qrot(qi, s["w"])
        e = att_error(s["q"], q_ref)
        tau = INERTIA * (KP_ATT * e + KD_ATT * (qrot(qi, w_ref) - w_body)) + np.cross(w_body, INERTIA * w_body)
        self.px4.wrench(f_body, tau)
        return s


class Mission(Node):
    def __init__(self, spin_deg, log_path):
        super().__init__("moonfall_dock")
        self.truth = Truth([CRAFT[k]["model"] for k in CRAFT])
        self.dock = Dock(self.truth.node)
        self.station = Craft(self, self.truth, "station")
        self.chaser = Craft(self, self.truth, "dreams")
        self.omega = np.radians(spin_deg)
        self.stage = "wait"
        self.t_stage = None
        self.t0 = None
        self.settled_since = None
        self.psi0 = self.psi_c0 = None
        self.psi_s = 0.0
        self.turns = 0.0
        self.verdict = None
        self.t_prev = None
        self.stamps = {}
        self.d = HOLD_D
        self.log = open(log_path, "w") if log_path else None
        self.done = threading.Event()
        self.create_timer(1.0 / RATE, self.tick)

    def go(self, stage, t):
        self.get_logger().info(f"t={t - self.t0:6.1f}s  {self.stage} -> {stage}  dock='{self.dock.state[:60]}'")
        self.stage, self.t_stage, self.settled_since = stage, t, None

    def tick(self):
        ss, cs = self.station.state(), self.chaser.state()
        if ss is None or cs is None or self.station.px4.status is None or self.chaser.px4.status is None:
            for c in (self.station, self.chaser):
                c.px4.raw((0, 0, 0), (0, 0, 0))
            return
        t = ss["t"]
        if self.t0 is None:
            self.t0, self.psi0, self.psi_c0 = t, yaw_of(ss["q"]), yaw_of(cs["q"])
            self.go("arm", t)
        dt = 0.0 if self.t_prev is None else max(0.0, t - self.t_prev)
        self.t_prev = t

        # Station: hold the origin, docking axis radial, spinning at omega (unwrapped yaw).
        spin = 0.0 if self.stage == "arm" else self.omega
        self.psi_s += spin * dt
        w_s = np.array([0.0, 0.0, spin])
        self.station.control(np.zeros(3), np.zeros(3), qyaw(self.psi0 + self.psi_s), w_s)

        # Chaser: on the station's axis, HOLD_D..NEST_D below the port. Its yaw blends
        # from where it held onto the station's spin with a smoothstep over SPINUP_S.
        port = ss["p"] + qrot(ss["q"], np.array([0.0, 0.0, -self.d]))
        target = self.psi0 + self.psi_s - self.turns
        if self.stage in ("arm", "hold"):
            psi_c, w_c = self.psi_c0, np.zeros(3)
        elif self.stage == "match":
            k = min(1.0, (t - self.t_stage) / SPINUP_S)
            s, ds = k * k * (3 - 2 * k), 6 * k * (1 - k) / SPINUP_S
            psi_c = (1 - s) * self.psi_c0 + s * target
            w_c = np.array([0.0, 0.0, s * spin + ds * (target - self.psi_c0)])
        else:
            psi_c, w_c = target, w_s
        q_c = qyaw(psi_c)
        v_port = ss["v"] + np.cross(ss["w"], port - ss["p"])
        if self.stage == "close":
            v_port = v_port + qrot(ss["q"], np.array([0.0, 0.0, CLOSE_SPEED]))
        self.chaser.control(port, v_port, q_c, w_c)

        nest = ss["p"] + qrot(ss["q"], np.array([0.0, 0.0, -NEST_D]))
        e_pos = float(np.linalg.norm(cs["p"] - nest if self.stage in ("close", "latch") else cs["p"] - port))
        e_yaw = float(np.degrees(wrap(yaw_of(cs["q"]) - yaw_of(ss["q"]))))
        e_ang = float(np.linalg.norm(att_error(cs["q"], ss["q"])))
        rate_err = float(np.degrees(np.linalg.norm(cs["w"] - ss["w"])))

        if self.stage == "arm":
            for c in (self.station, self.chaser):
                if not (c.px4.armed and c.px4.offboard) and self.every("arm" + c.model, t, 0.5):
                    c.px4.arm_offboard()
            if self.station.px4.armed and self.chaser.px4.armed and t - self.t_stage > 2.0:
                self.go("hold", t)
        elif self.stage in ("hold", "match"):
            ok = e_pos < 0.05 and (self.stage == "hold" or (abs(e_yaw) < 3.0 and rate_err < 1.0))
            ok = ok and (self.stage == "hold" or t - self.t_stage > SPINUP_S)
            self.settled_since = (self.settled_since or t) if ok else None
            if self.settled_since and t - self.settled_since > SETTLE_S:
                if self.stage == "hold":
                    # Whole turns between the station's unwrapped yaw and the chaser's,
                    # so the blend takes the short way round.
                    gap = self.psi0 + self.psi_s - self.psi_c0
                    self.turns = 2 * np.pi * np.round((gap - wrap(gap)) / (2 * np.pi))
                self.go("match" if self.stage == "hold" else "close", t)
        elif self.stage == "close":
            self.d = max(NEST_D, self.d - CLOSE_SPEED * dt)
            if self.d <= NEST_D:
                self.go("latch", t)
        elif self.stage == "latch":
            if e_pos < GATE_POS and e_ang < GATE_ANG and self.every("attach", t, 0.2):
                self.dock.attach()
            if self.dock.state == "attached":
                self.chaser.quiet = True
                self.go("docked", t)
        elif self.stage == "docked" and t - self.t_stage > 20.0:
            self.finish(t, "docked")
        if self.stage not in ("docked",) and t - self.t0 > TIMEOUT_S:
            self.finish(t, "timeout")

        if self.log and self.every("log", t, 0.1):
            self.log.write(json.dumps({
                "t": round(t - self.t0, 2), "stage": self.stage, "d": round(self.d, 3),
                "e_pos": round(e_pos, 4), "e_yaw": round(e_yaw, 2), "e_ang": round(e_ang, 4),
                "rate_err": round(rate_err, 2),
                "station_p": np.round(ss["p"], 3).tolist(), "chaser_p": np.round(cs["p"], 3).tolist(),
                "station_wz": round(float(ss["w"][2]), 4), "chaser_wz": round(float(cs["w"][2]), 4),
                "f_chaser": np.round(self.chaser.px4.last[0], 3).tolist(),
                "t_chaser": np.round(self.chaser.px4.last[1], 4).tolist(),
                "dock": self.dock.state[:80]}) + "\n")

    def every(self, key, t, period):
        if t - self.stamps.get(key, -1e9) >= period:
            self.stamps[key] = t
            return True
        return False

    def finish(self, t, verdict):
        if self.done.is_set():
            return
        self.get_logger().info(f"t={t - self.t0:6.1f}s  RESULT {verdict}")
        self.verdict = verdict
        self.done.set()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--spin", type=float, default=10.0, help="station spin, deg/s (sign = direction)")
    ap.add_argument("--log", default="")
    args = ap.parse_args()
    rclpy.init()
    m = Mission(args.spin, args.log)
    threading.Thread(target=rclpy.spin, args=(m,), daemon=True).start()
    m.done.wait()
    for c in (m.station, m.chaser):
        c.px4.disarm()
    time.sleep(0.5)
    if m.log:
        m.log.close()
    print("RESULT", m.verdict, flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
