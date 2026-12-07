#!/usr/bin/env python3
"""Drive executor for the lunar rover.

    in   /rover/cmd      std_msgs/String
             goto x y        drive to a site-frame point
             stop            stop here
    in   /rover/mission_supervisor/command   std_msgs/String, JSON (or /rover/explore/leg, the same
                                             with a session, from an explorer in service mode)
             {"type": "goto", "target_id", "n", "e", "arrive_radius_m"}
             {"type": "hold", "hold_id"}
         the frontier explorer's executor protocol (earth-rover compute/mapping/explorer.py)
    out  /rover/mission_supervisor/event     {"type": "arrived"|"failed", "target_id"} / {"type": "held", "hold_id"}
    out  /rover/state    std_msgs/String, JSON at 2 Hz

There is no GPS on the Moon, so nothing here uses global positions: goals are
site-frame points sent to PX4's Ackermann controller as offboard position
setpoints in its local frame (which is the site frame, see lunar_common).
"""
import json
import math

import numpy as np
import rclpy
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint
from rclpy.node import Node
from std_msgs.msg import String

from lunar_common import QOS_IN, Px4, site_to_ned

RATE = 10.0
ARRIVE = 1.0           # m, PX4's NAV_ACC_RAD for this airframe


class Rover(Node):
    def __init__(self):
        super().__init__("rover_ctl")
        self.px4 = Px4(self, "rover", 1)
        self.mode_pub = self.create_publisher(OffboardControlMode, "/rover/fmu/in/offboard_control_mode", QOS_IN)
        self.sp_pub = self.create_publisher(TrajectorySetpoint, "/rover/fmu/in/trajectory_setpoint", QOS_IN)
        self.state_pub = self.create_publisher(String, "/rover/state", 10)
        self.create_subscription(String, "/rover/cmd", self.on_cmd, 10)
        self.create_subscription(String, "/rover/mission_supervisor/command", self.on_leg, 10)
        self.create_subscription(String, "/rover/explore/leg", self.on_leg, 10)      # service-mode explorer
        self.event_pub = self.create_publisher(String, "/rover/mission_supervisor/event", 10)
        self.target_id, self.arrive = None, ARRIVE
        self.goal = None
        self.mode = "idle"
        self.ticks = 0
        self.create_timer(1.0 / RATE, self.tick)

    def on_cmd(self, msg):
        words = msg.data.split()
        if not words:
            return
        try:
            if words[0].lower() == "goto":
                self.goal = np.array([float(words[1]), float(words[2])])
                self.mode = "drive"
                self.target_id, self.arrive = None, ARRIVE
            elif words[0].lower() == "stop":
                self.goal = None if self.px4.pose is None else self.px4.pose.p[:2].copy()
                self.mode = "stop"
            self.get_logger().info(f"{self.mode} {self.goal}")
        except (ValueError, IndexError):
            self.get_logger().warn(f"bad command: {msg.data}")

    def on_leg(self, msg):
        try:
            c = json.loads(msg.data)
        except ValueError:
            return
        if c.get("type") == "goto":
            self.goal = np.array([float(c["e"]), float(c["n"])])
            self.target_id, self.arrive = c.get("target_id"), max(ARRIVE, float(c.get("arrive_radius_m", ARRIVE)))
            if self.mode != "drive":
                self.get_logger().info(f"explorer leg {self.target_id} -> {self.goal}")
            self.mode = "drive"
        elif c.get("type") == "hold":
            self.goal = None if self.px4.pose is None else self.px4.pose.p[:2].copy()
            self.mode, self.target_id = "stop", None
            self.event({"type": "held", "hold_id": c.get("hold_id")})

    def event(self, ev):
        self.event_pub.publish(String(data=json.dumps(ev)))

    def tick(self):
        self.ticks += 1
        s = self.px4.pose
        if self.ticks % int(RATE / 2) == 0:
            out = {"mode": self.mode, "armed": self.px4.armed, "offboard": self.px4.offboard}
            if s is not None:
                out["p"] = [round(float(v), 3) for v in s.p]
                out["yaw"] = round(s.yaw, 3)
                out["speed"] = round(float(np.linalg.norm(s.v)), 3)
            if self.goal is not None:
                out["goal"] = [round(float(v), 3) for v in self.goal]
            self.state_pub.publish(String(data=json.dumps(out)))
        if s is None or self.goal is None:
            return
        m = OffboardControlMode()
        m.position = True
        self.mode_pub.publish(m)
        sp = TrajectorySetpoint()
        ned = site_to_ned(np.r_[self.goal, 0.0])
        sp.position = [float(ned[0]), float(ned[1]), math.nan]
        sp.velocity = [math.nan] * 3
        sp.acceleration = [math.nan] * 3
        sp.yaw = math.nan
        self.sp_pub.publish(sp)
        if self.mode == "drive":
            if float(np.hypot(*(self.goal - s.p[:2]))) < self.arrive:
                self.mode = "arrived"
                if self.target_id is not None:
                    self.event({"type": "arrived", "target_id": self.target_id})
            elif not (self.px4.armed and self.px4.offboard) and self.ticks % int(RATE) == 0:
                self.px4.arm_offboard()


def main():
    rclpy.init()
    rclpy.spin(Rover())


if __name__ == "__main__":
    main()
