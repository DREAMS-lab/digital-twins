#!/usr/bin/env python3
"""South pole moonbase mission: the hopper surveys the base while the rover drives to it.

    moonbase_mission.py LOG.jsonl [--alt 20] [--radius 65] [--points 12]

  1. takeoff   the hopper leaves the rover's pad and climbs 6 m
  2. transit   the rover drives to the moonbase apron (46 m out on the base's +X axis); the
               hopper climbs to the survey height and flies to the first ring point
  3. survey    the hopper flies a ring of --points round the base at --radius m, --alt m
               above the pad, its forward camera turned on the base
  4. return    once the rover is parked on the apron, the hopper comes back over it
  5. land      lands on the rover's pad and latches: the mission is complete

Drives the executors (/rover/cmd, /dreams/cmd) and follows /rover/state, /dreams/state.
One JSON row per second goes to LOG (stage, both poses, distances), the plan once to
/lunar/mission/plan and the progress to /lunar/mission/state (both std_msgs/String JSON,
for the HUD). The last line on stdout is 'RESULT <verdict> <json>'.
"""
import argparse
import json
import math
import signal
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from lunar_common import site

TAKEOFF_M = 6.0
ARRIVE_M = 2.0               # a ring point counts as flown inside this
TIMEOUTS = {"takeoff": 90, "transit": 240, "survey": 420, "return": 240, "land": 180}


class Mission(Node):
    def __init__(self, log, alt, radius, points):
        super().__init__("moonbase_mission")
        s = site()
        b = s["moonbase"]
        if not b:
            raise SystemExit("this terrain has no moonbase (rebuild it with install.sh)")
        self.base = np.array([b["x"], b["y"], b["z"]])
        self.apron = np.array([b["apron"]["x"], b["apron"]["y"]])
        self.alt_z = b["z"] + alt
        home = np.array([s["spawn"]["x"], s["spawn"]["y"]])
        a0 = math.atan2(home[1] - self.base[1], home[0] - self.base[0])
        # counter-clockwise from the point nearest the rover's start
        self.ring = [self.base[:2] + radius * np.array([math.cos(a0 + 2 * math.pi * k / points),
                                                        math.sin(a0 + 2 * math.pi * k / points)])
                     for k in range(points)]
        self.log = open(log, "a")
        self.rover, self.hopper = {}, {}
        self.create_subscription(String, "/rover/state", lambda m: self._state(self.rover, m), 10)
        self.create_subscription(String, "/dreams/state", lambda m: self._state(self.hopper, m), 10)
        self.rcmd = self.create_publisher(String, "/rover/cmd", 10)
        self.hcmd = self.create_publisher(String, "/dreams/cmd", 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.plan_pub = self.create_publisher(String, "/lunar/mission/plan", latched)
        self.state_pub = self.create_publisher(String, "/lunar/mission/state", 10)
        self.plan_pub.publish(String(data=json.dumps({
            "mission": "moonbase", "base": self.base.round(2).tolist(), "apron": self.apron.round(2).tolist(),
            "ring": [p.round(2).tolist() for p in self.ring], "survey_z": round(self.alt_z, 2),
            "radius_m": radius, "alt_m": alt})))
        self.stage, self.t_stage, self.t0 = "takeoff", time.time(), time.time()
        self.k = 0
        self.note = ""

    @staticmethod
    def _state(d, m):
        try:
            d.clear()
            d.update(json.loads(m.data))
        except ValueError:
            pass

    def say(self, pub, text):
        pub.publish(String(data=text))

    def goto_ring(self, k):
        p = self.ring[k]
        yaw = math.atan2(self.base[1] - p[1], self.base[0] - p[0])      # forward camera on the base
        self.say(self.hcmd, f"goto {p[0]:.2f} {p[1]:.2f} {self.alt_z:.2f} {yaw:.3f}")

    def next(self, stage, note=""):
        self.stage, self.t_stage, self.note = stage, time.time(), note
        self.get_logger().info(f"{stage} {note}")

    def row(self):
        r, h = self.rover.get("p"), self.hopper.get("p")
        out = {"t": round(time.time() - self.t0, 1), "stage": self.stage, "note": self.note,
               "ring_k": self.k, "ring_n": len(self.ring),
               "rover": r, "rover_mode": self.rover.get("mode"),
               "hopper": h, "hopper_mode": self.hopper.get("mode"), "pad": self.hopper.get("pad")}
        if r:
            out["rover_to_apron_m"] = round(float(np.hypot(*(np.array(r[:2]) - self.apron))), 2)
            out["rover_to_base_m"] = round(float(np.hypot(*(np.array(r[:2]) - self.base[:2]))), 1)
        if h:
            out["hopper_to_base_m"] = round(float(np.hypot(*(np.array(h[:2]) - self.base[:2]))), 1)
            out["hopper_height_m"] = round(float(h[2] - self.base[2]), 1)
        return out

    def run(self):
        last_row = t_sent = 0.0
        sent = None
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if not self.rover or not self.hopper:
                if time.time() - self.t0 > 30:
                    return "failed", {"why": "no state from the rover or the hopper executor"}
                continue
            h, hmode = self.hopper.get("p"), self.hopper.get("mode")
            rmode = self.rover.get("mode")
            if time.time() - self.t_stage > TIMEOUTS[self.stage]:
                self.say(self.hcmd, "hold")
                self.say(self.rcmd, "stop")
                return "failed", {"why": f"{self.stage} timed out after {TIMEOUTS[self.stage]} s", **self.row()}

            if self.stage == "takeoff":
                # hopper_ctl falls back to docked if PX4 will not arm yet (just after a reset)
                if hmode == "docked" and (sent != "takeoff" or time.time() - t_sent > 25.0):
                    self.say(self.hcmd, f"takeoff {TAKEOFF_M}")
                    sent, t_sent = "takeoff", time.time()
                if hmode == "fly" and h and self.hopper.get("target") and \
                        abs(h[2] - self.hopper["target"][2]) < 1.0:
                    self.say(self.rcmd, f"goto {self.apron[0]:.2f} {self.apron[1]:.2f}")
                    self.k = 0
                    self.goto_ring(0)
                    self.next("transit", "rover to the apron, hopper to the survey ring")
            elif self.stage in ("transit", "survey"):
                if self.stage == "transit" and self.t_stage + 2 < time.time() and rmode not in ("drive", "arrived"):
                    self.say(self.rcmd, f"goto {self.apron[0]:.2f} {self.apron[1]:.2f}")
                if h and math.dist(h[:2], self.ring[self.k]) < ARRIVE_M and abs(h[2] - self.alt_z) < 1.5:
                    if self.stage == "transit":
                        self.next("survey", f"ring point 1 of {len(self.ring)}")
                    self.k += 1
                    if self.k == len(self.ring):
                        self.next("return", "survey flown")
                    else:
                        self.note = f"ring point {self.k + 1} of {len(self.ring)}"
                        self.goto_ring(self.k)
            elif self.stage == "return":
                if rmode == "arrived":
                    r = self.rover["p"]
                    if sent != "over":
                        self.say(self.hcmd, f"goto {r[0]:.2f} {r[1]:.2f} {r[2] + 8:.2f}")
                        sent = "over"
                    if h and math.dist(h[:2], r[:2]) < 3.0:
                        self.say(self.hcmd, "land")
                        self.next("land", "descending onto the rover's pad")
                else:
                    self.note = "waiting for the rover on the apron"
            elif self.stage == "land":
                if hmode == "docked" and str(self.hopper.get("pad", "")).lower().startswith("attach"):
                    self.next("done", "latched on the rover")
                    out = self.row()
                    self.emit(out)
                    return "completed", out

            if time.time() - last_row >= 1.0:
                last_row = time.time()
                self.emit(self.row())
        return "stopped", {}

    def emit(self, row):
        self.log.write(json.dumps(row) + "\n")
        self.log.flush()
        self.state_pub.publish(String(data=json.dumps(row)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--alt", type=float, default=20.0)
    ap.add_argument("--radius", type=float, default=65.0)
    ap.add_argument("--points", type=int, default=12)
    a = ap.parse_args()
    rclpy.init()
    m = Mission(a.log, a.alt, a.radius, a.points)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        verdict, info = m.run()
    except KeyboardInterrupt:
        verdict, info = "stopped", m.row()
        for _ in range(3):           # leave both vehicles where they are
            m.say(m.hcmd, "hold")
            m.say(m.rcmd, "stop")
            time.sleep(0.1)
    print("RESULT", verdict, json.dumps(info), flush=True)
    sys.exit(0 if verdict == "completed" else 1)


if __name__ == "__main__":
    main()
