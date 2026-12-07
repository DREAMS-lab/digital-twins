#!/usr/bin/env python3
"""Rover lidar SLAM -> PX4 external vision (LUNAR_NAV_ROVER=slam).

    in   /rover/slam/pose                        geometry_msgs/PoseStamped, frame map = site (ENU)
         from earth-rover compute/mapping/rover_mapper.py (gps:=false, initial_pose = the
         rover's spawn in the site frame, publish_z:=true), in the compute sidecar
    out  /rover/fmu/in/vehicle_visual_odometry   px4_msgs/VehicleOdometry: position and heading

This replaces Gazebo's odometry in the rover's EKF2, so the rover's position,
and the pad position the hopper flies home to, are what the lidar map says.
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import VehicleOdometry
from rclpy.node import Node

from lunar_common import QOS_IN, ev_odometry, yaw_of

SIGMA_XY, SIGMA_Z, SIGMA_YAW = 0.10, 0.30, math.radians(1.0)


class SlamEv(Node):
    def __init__(self):
        super().__init__("rover_slam_ev")
        self.pub = self.create_publisher(VehicleOdometry, "/rover/fmu/in/vehicle_visual_odometry", QOS_IN)
        self.create_subscription(PoseStamped, "/rover/slam/pose", self.on_pose, 10)
        self.last, self.n = None, 0

    def on_pose(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.last is not None and t <= self.last:
            return
        self.last = t
        p, o = m.pose.position, m.pose.orientation
        yaw = yaw_of((o.w, o.x, o.y, o.z))
        self.pub.publish(ev_odometry(t, (p.x, p.y, p.z), yaw, (SIGMA_XY, SIGMA_XY, SIGMA_Z), SIGMA_YAW))
        self.n += 1
        if self.n == 1:
            self.get_logger().info(f"first SLAM pose: site ({p.x:.2f}, {p.y:.2f}, {p.z:.2f}) yaw {math.degrees(yaw):.1f} deg")


def main():
    rclpy.init()
    rclpy.spin(SlamEv())


if __name__ == "__main__":
    main()
