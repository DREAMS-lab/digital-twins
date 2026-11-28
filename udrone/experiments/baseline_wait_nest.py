#!/usr/bin/env python3
"""Block until xudrone is latched at the nest and idle, then exit 0.

Used so a baseline campaign does not restart the twin over a live tour.
Exit 1 if that does not happen within 25 minutes.
"""
from __future__ import annotations

import json
import math
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

HOLD_S = 45.0
TIMEOUT_S = 25 * 60.0


class Watch(Node):
    def __init__(self):
        super().__init__("coral_baseline_wait")
        self.status = None
        self.create_subscription(String, "/coral/status", self._on, 10)

    def _on(self, m):
        try:
            self.status = json.loads(m.data)
        except ValueError:
            pass


def nest_idle(st):
    if not st or st.get("busy") or st.get("latch") != "attached":
        return False
    boat = st.get("boat") or {}
    auv = st.get("auv") or {}
    if None in (boat.get("x"), boat.get("y"), auv.get("x"), auv.get("y"), auv.get("z")):
        return False
    if math.hypot(boat["x"], boat["y"]) > 1.5:
        return False
    if math.hypot(auv["x"] - boat["x"], auv["y"] - boat["y"]) > 0.8:
        return False
    if abs(auv["z"] + 0.14) > 0.5:
        return False
    return True


def main():
    rclpy.init()
    node = Watch()
    quiet = None
    last_note = 0.0
    end = time.time() + TIMEOUT_S
    rc = 1
    while time.time() < end and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.2)
        st = node.status
        if nest_idle(st):
            if quiet is None:
                quiet = time.time()
                print("IDLE_START", flush=True)
            elif time.time() - quiet >= HOLD_S:
                print("NEST_IDLE", flush=True)
                rc = 0
                break
        else:
            if quiet is not None:
                print("BUSY_AGAIN", flush=True)
            quiet = None
            now = time.time()
            if now - last_note > 15:
                phase = (st or {}).get("phase")
                latch = (st or {}).get("latch")
                auv = (st or {}).get("auv") or {}
                print(
                    f"WAIT phase={phase} latch={latch} "
                    f"auv=({auv.get('x')},{auv.get('y')},{auv.get('z')})",
                    flush=True,
                )
                last_note = now
    else:
        print("STILL_BUSY", flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return rc


if __name__ == "__main__":
    sys.exit(main())
