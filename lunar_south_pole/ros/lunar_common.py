"""Shared pieces for the lunar south pole nodes.

Frames. "site" is the Gazebo world frame: origin on the ridge summit, +Z up,
+X/+Y along the DEM grid. PX4 calls site +Y north and site +X east, so its
local NED position (n, e, d) is site (e, n, -d). Bodies are FLU here and FRD in
PX4. Neither vehicle has GPS or a compass: both estimators are aided only by
odometry expressed in this frame, so their positions are directly comparable
and anything either one maps lands in the same map.
"""
import json
import math

import numpy as np
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import VehicleCommand, VehicleOdometry, VehicleStatus

HOME_DIR = "/root/lunar_south_pole"
G_MOON = 1.62

QOS_OUT = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST,
                     depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL)
QOS_IN = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=5)

# NED -> ENU is a half turn about (1, 1, 0); FRD -> FLU a half turn about x.
_Q_ENU_NED = np.array([0.0, math.sqrt(0.5), math.sqrt(0.5), 0.0])
_Q_FRD_FLU = np.array([0.0, 1.0, 0.0, 0.0])


def site():
    return json.load(open(f"{HOME_DIR}/terrain/site.json"))


def sensors():
    return json.load(open(f"{HOME_DIR}/sensors.json"))


# ---- quaternions (w, x, y, z) ----
def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([aw * bw - ax * bx - ay * by - az * bz,
                     aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw])


def qconj(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


def qrot(q, v):
    return qmul(qmul(q, np.r_[0.0, v]), qconj(q))[1:]


def qyaw(psi):
    return np.array([math.cos(psi / 2), 0.0, 0.0, math.sin(psi / 2)])


def qrpy(roll, pitch, yaw):
    return qmul(qyaw(yaw), qmul(np.array([math.cos(pitch / 2), 0.0, math.sin(pitch / 2), 0.0]),
                                np.array([math.cos(roll / 2), math.sin(roll / 2), 0.0, 0.0])))


def yaw_of(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def att_error(q, q_ref):
    """Rotation vector (body frame) taking q to q_ref."""
    e = qmul(qconj(q), q_ref)
    if e[0] < 0:
        e = -e
    return 2.0 * e[1:]


def ned_to_site(v):
    return np.array([v[1], v[0], -v[2]])


def site_to_ned(v):
    return np.array([v[1], v[0], -v[2]])


def ev_odometry(t_sample, p, yaw, sigma_p, sigma_yaw, reset=0):
    """VehicleOdometry for /<ns>/fmu/in/vehicle_visual_odometry from a site-frame position and heading.

    t_sample: sim seconds the estimate is for (PX4's clock is sim time in lockstep). Only the heading
    of the orientation is meant to be fused (EKF2_EV_CTRL yaw bit); velocity is left out."""
    m = VehicleOdometry()
    m.timestamp = m.timestamp_sample = int(t_sample * 1e6)
    m.pose_frame = VehicleOdometry.POSE_FRAME_NED
    m.position = [float(v) for v in site_to_ned(np.asarray(p, float))]
    q = qmul(qmul(qconj(_Q_ENU_NED), qyaw(yaw)), qconj(_Q_FRD_FLU))
    m.q = [float(v) for v in q / np.linalg.norm(q)]
    m.velocity_frame = VehicleOdometry.VELOCITY_FRAME_NED
    m.velocity = [math.nan] * 3
    m.angular_velocity = [math.nan] * 3
    sx, sy, sz = sigma_p
    m.position_variance = [float(sy * sy), float(sx * sx), float(sz * sz)]
    m.orientation_variance = [1.0, 1.0, float(sigma_yaw * sigma_yaw)]
    m.velocity_variance = [math.nan] * 3
    m.reset_counter = int(reset) % 256
    m.quality = 100
    return m


class Pose:
    """One PX4 estimate in the site frame: p, v (site), q (body FLU -> site), w (body FLU)."""

    def __init__(self, msg: VehicleOdometry):
        self.t = msg.timestamp_sample * 1e-6
        self.p = ned_to_site(np.array(msg.position, dtype=float))
        q = qmul(qmul(_Q_ENU_NED, np.array(msg.q, dtype=float)), _Q_FRD_FLU)
        self.q = q / np.linalg.norm(q)
        v = np.array(msg.velocity, dtype=float)
        if msg.velocity_frame == VehicleOdometry.VELOCITY_FRAME_BODY_FRD:
            self.v = qrot(self.q, v * [1, -1, -1])
        else:
            self.v = ned_to_site(v)
        self.w = np.array(msg.angular_velocity, dtype=float) * [1, -1, -1]
        self.valid = bool(np.all(np.isfinite(self.p)) and np.all(np.isfinite(self.q)))

    @property
    def yaw(self):
        return yaw_of(self.q)


class Px4:
    """Odometry, status and commands of one PX4 instance (namespace ns)."""

    def __init__(self, node, ns, sysid):
        self.ns, self.sysid = ns, sysid
        self.pose = None
        self.status = None
        self.cmd = node.create_publisher(VehicleCommand, f"/{ns}/fmu/in/vehicle_command", QOS_IN)
        node.create_subscription(VehicleOdometry, f"/{ns}/fmu/out/vehicle_odometry", self._odom, QOS_OUT)
        for name in ("vehicle_status_v1", "vehicle_status"):
            node.create_subscription(VehicleStatus, f"/{ns}/fmu/out/{name}", self._status, QOS_OUT)

    def _odom(self, m):
        p = Pose(m)
        if p.valid:
            self.pose = p

    def _status(self, m):
        self.status = m

    @property
    def armed(self):
        return self.status is not None and self.status.arming_state == 2

    @property
    def offboard(self):
        return self.status is not None and self.status.nav_state == 14

    def command(self, c, p1=0.0, p2=0.0):
        m = VehicleCommand()
        m.command, m.param1, m.param2 = c, float(p1), float(p2)
        m.target_system, m.target_component = self.sysid, 1
        m.source_system, m.source_component, m.from_external = 1, 1, True
        self.cmd.publish(m)

    def arm_offboard(self):
        self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1, 6)
        self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1)

    def disarm(self, force=True):
        self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0, 21196 if force else 0)
