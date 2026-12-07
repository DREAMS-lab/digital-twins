#!/usr/bin/env python3
"""Drive executor for the lunar rover.

    in   /rover/cmd      std_msgs/String
             goto x y        drive to a site-frame point
             stop            stop here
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
            elif words[0].lower() == "stop":
                self.goal = None if self.px4.pose is None else self.px4.pose.p[:2].copy()
                self.mode = "stop"
            self.get_logger().info(f"{self.mode} {self.goal}")
        except (ValueError, IndexError):
            self.get_logger().warn(f"bad command: {msg.data}")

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
            if float(np.hypot(*(self.goal - s.p[:2]))) < ARRIVE:
                self.mode = "arrived"
            elif not (self.px4.armed and self.px4.offboard) and self.ticks % int(RATE) == 0:
                self.px4.arm_offboard()


def main():
    rclpy.init()
    rclpy.spin(Rover())


if __name__ == "__main__":
    main()
