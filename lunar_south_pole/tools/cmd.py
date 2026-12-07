#!/usr/bin/env python3
"""Send one command to a vehicle and print its state while it acts.

    cmd.py dreams "takeoff 8" [SECONDS]
    cmd.py rover "goto -45 -60" 60
    cmd.py dreams "" 10          # just watch

Run inside the container with ROS sourced (ROS_DOMAIN_ID as start_lunar.sh sets it).
"""
import json
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def main():
    ns, text = sys.argv[1], sys.argv[2]
    seconds = float(sys.argv[3]) if len(sys.argv) > 3 else 20.0
    rclpy.init()
    node = Node(f"lunar_cmd_{ns}")
    pub = node.create_publisher(String, f"/{ns}/cmd", 10)
    last = {"t": 0.0}

    def show(msg):
        now = time.time()
        if now - last["t"] < 1.9:
            return
        last["t"] = now
        s = json.loads(msg.data)
        keep = {k: s[k] for k in s if k not in ("note",) or s[k]}
        print(json.dumps(keep), flush=True)

    node.create_subscription(String, f"/{ns}/state", show, 10)
    end = time.time() + seconds
    sent = not text
    t0 = time.time()
    while rclpy.ok() and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
        if not sent and time.time() - t0 > 1.0 and pub.get_subscription_count() > 0:
            pub.publish(String(data=text))
            print(f"-> /{ns}/cmd: {text}", flush=True)
            sent = True
    if not sent:
        print(f"nothing is listening on /{ns}/cmd", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
