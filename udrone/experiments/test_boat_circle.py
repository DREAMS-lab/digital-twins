#!/usr/bin/env python3
"""Live acceptance test: otter_k one lap, 20 m diameter at 0.5 m/s.

Pass when mean radius is within 0.5 m of 10 m and mean speed within 0.05 m/s
of 0.5 m/s (dream-build-fly plan §2.1).
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
import uuid

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

RADIUS_TOL_M = 0.5
SPEED_TOL_MPS = 0.05


class Coral(Node):
    def __init__(self):
        super().__init__("coral_circle_test")
        self.pub = self.create_publisher(String, "/coral/command", 10)
        self.events = []
        self.status = None
        self.create_subscription(String, "/coral/event", self._on_evt, 10)
        self.create_subscription(String, "/coral/status", self._on_sts, 10)

    def _on_evt(self, m):
        try:
            self.events.append(json.loads(m.data))
        except ValueError:
            pass

    def _on_sts(self, m):
        try:
            self.status = json.loads(m.data)
        except ValueError:
            pass

    def send(self, cmd):
        self.pub.publish(String(data=json.dumps(cmd)))


def spin_for(node, seconds):
    end = time.time() + seconds
    while time.time() < end and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--diameter", type=float, default=20.0)
    p.add_argument("--speed", type=float, default=0.5)
    p.add_argument("--laps", type=float, default=1.0)
    p.add_argument("--timeout", type=float, default=220.0)
    p.add_argument("--out", default="/root/log/coral_circle_test")
    args = p.parse_args()
    os.makedirs(args.out, exist_ok=True)

    rclpy.init()
    node = Coral()
    spin_for(node, 2.0)
    cid = f"circle-{uuid.uuid4().hex[:8]}"
    cmd = {
        "type": "circle",
        "id": cid,
        "diameter_m": args.diameter,
        "speed_mps": args.speed,
        "laps": args.laps,
        "direction": "ccw",
    }
    print(f"send {cmd}", flush=True)
    node.events.clear()
    node.send(cmd)

    done = None
    seen = 0
    t0 = time.time()
    while time.time() - t0 < args.timeout and rclpy.ok():
        spin_for(node, 0.2)
        while seen < len(node.events):
            ev = node.events[seen]
            seen += 1
            if ev.get("id") != cid:
                continue
            brief = {k: ev[k] for k in ("type", "lap", "mean_radius_m", "mean_speed_mps",
                                        "reason", "elapsed_s") if k in ev}
            print(f"event {brief}", flush=True)
            if ev.get("type") in ("circle_done", "failed", "rejected", "aborted"):
                done = ev
                break
        if done is not None:
            break

    report = {
        "command": cmd,
        "event": done,
        "elapsed_s": round(time.time() - t0, 2),
        "status": node.status,
    }
    if done is None:
        report["pass"] = False
        report["reason"] = "timeout"
    elif done.get("type") != "circle_done":
        report["pass"] = False
        report["reason"] = done.get("reason") or done.get("type")
    else:
        mean_r = float(done.get("mean_radius_m") or 0.0)
        mean_v = float(done.get("mean_speed_mps") or 0.0)
        r_ok = abs(mean_r - 0.5 * args.diameter) <= RADIUS_TOL_M
        v_ok = abs(mean_v - args.speed) <= SPEED_TOL_MPS
        report["mean_radius_m"] = mean_r
        report["mean_speed_mps"] = mean_v
        report["radius_ok"] = r_ok
        report["speed_ok"] = v_ok
        report["pass"] = bool(r_ok and v_ok)
        report["reason"] = (
            "ok" if report["pass"]
            else f"radius {mean_r:.2f} (need ~{0.5*args.diameter:.1f}±{RADIUS_TOL_M}) "
                 f"speed {mean_v:.3f} (need ~{args.speed:.2f}±{SPEED_TOL_MPS})"
        )

    path = os.path.join(args.out, "result.json")
    with open(path, "w") as f:
        json.dump(report, f, indent=2)
    print(json.dumps(report, indent=2), flush=True)
    print(f"wrote {path}", flush=True)
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if report.get("pass") else 1)


if __name__ == "__main__":
    main()
