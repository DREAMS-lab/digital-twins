#!/usr/bin/env python3
"""One frame for both vehicles: odometry and TF in "site".

    in   /rover/fmu/out/vehicle_odometry, /dreams/fmu/out/vehicle_odometry   (PX4 EKF2, NED/FRD)
    out  /rover/odom, /dreams/odom     nav_msgs/Odometry, frame "site", child "<ns>/base_link"
         /tf                            site -> rover/base_link, site -> dreams/base_link
         /tf_static                     <ns>/base_link -> each sensor, and its optical frame

Neither estimator has GPS or a compass; both are aided by odometry in the site
frame. So a lidar point from the rover and a pixel from the hopper transform
into the same map through this tree, which is what map sharing between the two
needs. Swap the odometry source for a SLAM front end and nothing here changes.
"""
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleOdometry
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from lunar_common import QOS_OUT, Pose, qconj, qrot, qrpy, sensors

# Camera link (x forward, y left, z up) -> optical frame (z forward, x right, y down).
OPTICAL = qrpy(-1.5707963, 0.0, -1.5707963)


def transform(parent, child, p, q, stamp=None):
    t = TransformStamped()
    if stamp is not None:
        t.header.stamp = stamp
    t.header.frame_id, t.child_frame_id = parent, child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (float(v) for v in p)
    t.transform.rotation.w, t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z = (
        float(v) for v in q)
    return t


class SiteTf(Node):
    def __init__(self):
        super().__init__("site_tf")
        self.tf = TransformBroadcaster(self)
        self.static = StaticTransformBroadcaster(self)
        frames = sensors()
        out = []
        for ns in ("rover", "dreams"):
            for name, (x, y, z, roll, pitch, yaw) in frames[ns].items():
                out.append(transform(f"{ns}/base_link", f"{ns}/{name}", (x, y, z), qrpy(roll, pitch, yaw)))
                if name in frames["cameras"]:
                    out.append(transform(f"{ns}/{name}", f"{ns}/{name}_optical", (0, 0, 0), OPTICAL))
        self.static.sendTransform(out)
        self.pubs = {}
        for ns in ("rover", "dreams"):
            self.pubs[ns] = self.create_publisher(Odometry, f"/{ns}/odom", 10)
            self.create_subscription(VehicleOdometry, f"/{ns}/fmu/out/vehicle_odometry",
                                     lambda m, ns=ns: self.on_odom(ns, m), QOS_OUT)

    def on_odom(self, ns, msg):
        pose = Pose(msg)
        if not pose.valid:
            return
        us = msg.timestamp_sample or msg.timestamp
        stamp = rclpy.time.Time(nanoseconds=int(us) * 1000).to_msg()
        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id, o.child_frame_id = "site", f"{ns}/base_link"
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = (float(v) for v in pose.p)
        (o.pose.pose.orientation.w, o.pose.pose.orientation.x,
         o.pose.pose.orientation.y, o.pose.pose.orientation.z) = (float(v) for v in pose.q)
        body_v = qrot(qconj(pose.q), pose.v)          # twist is in the child frame
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = (float(v) for v in body_v)
        o.twist.twist.angular.x, o.twist.twist.angular.y, o.twist.twist.angular.z = (float(v) for v in pose.w)
        self.pubs[ns].publish(o)
        self.tf.sendTransform(transform("site", f"{ns}/base_link", pose.p, pose.q, stamp))


def main():
    rclpy.init()
    rclpy.spin(SiteTf())


if __name__ == "__main__":
    main()
