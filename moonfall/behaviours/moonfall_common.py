"""Shared pieces for the moonfall-dreams behaviours.

Frames: Gazebo world is ENU with the LVLH convention of the lunar_orbit world
(+X along-track, +Y cross-track, +Z radial); craft bodies are FLU. PX4 takes
offboard thrust and torque in body FRD, normalized; GAIN_* convert N and N m
into those units (measured by calibrate.py on the 2 kg craft, 1 N nozzles).
"""
import os
import threading
import time

import numpy as np

os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")

from gz.transport13 import Node as GzNode  # noqa: E402
from gz.msgs10.empty_pb2 import Empty  # noqa: E402
from gz.msgs10.odometry_pb2 import Odometry  # noqa: E402
from gz.msgs10.stringmsg_pb2 import StringMsg  # noqa: E402

from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy  # noqa: E402
from px4_msgs.msg import (OffboardControlMode, VehicleThrustSetpoint,  # noqa: E402
                          VehicleTorqueSetpoint, VehicleCommand, VehicleStatus)

MASS = 2.0
INERTIA = np.array([0.02167, 0.02167, 0.04])
MEAN_MOTION = 8.892e-4
# N (or N m) per unit of PX4 normalized setpoint, body FLU axes.
GAIN_F = np.array([4.93, 4.95, 3.92])
GAIN_T = np.array([0.478, 0.481, 0.96])
LIMIT_F = 0.5
LIMIT_T = 0.5
# Smallest normalized setpoint per FRD axis (force x, y, z, torque x, y, z) that PX4's
# 6-DOF allocator does not zero (it stops any motor below 2%; deadzone.py measures these).
FLOOR = np.array([0.016, 0.016, 0.021, 0.021, 0.021, 0.021])

CRAFT = {
    "station": {"model": "moonfall_station_0", "ns": "station", "sysid": 1},
    "dreams": {"model": "moonfall_dreams_1", "ns": "dreams", "sysid": 2},
}

QOS_OUT = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST,
                     depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL)
QOS_IN = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=5)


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
    return np.array([np.cos(psi / 2), 0.0, 0.0, np.sin(psi / 2)])


def yaw_of(q):
    w, x, y, z = q
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def att_error(q, q_ref):
    """Rotation vector (body frame) taking q to q_ref."""
    e = qmul(qconj(q), q_ref)
    if e[0] < 0:
        e = -e
    return 2.0 * e[1:]


def cw_force(p, v, n=MEAN_MOTION, m=MASS):
    """Clohessy-Wiltshire force the dynamics plugin applies (world frame)."""
    return m * np.array([-2 * n * v[2], -n * n * p[1], 3 * n * n * p[2] + 2 * n * v[0]])


class Truth:
    """Latest ground-truth odometry of each craft from MoonfallDynamics."""

    def __init__(self, models):
        self.lock = threading.Lock()
        self.state = {}
        self.node = GzNode()
        for m in models:
            self.node.subscribe(Odometry, f"/model/{m}/truth", self._cb(m))

    def _cb(self, model):
        def cb(msg):
            s = {"t": msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9,
                 "p": np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z]),
                 "q": np.array([msg.pose.orientation.w, msg.pose.orientation.x,
                                msg.pose.orientation.y, msg.pose.orientation.z]),
                 "v": np.array([msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z]),
                 "w": np.array([msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z])}
            with self.lock:
                self.state[model] = s
        return cb

    def get(self, model):
        with self.lock:
            return self.state.get(model)


class Dock:
    """LinkAttacher latch between the station belly port and the chaser."""

    def __init__(self, gz_node):
        self.node = gz_node
        self.attach_pub = gz_node.advertise("/moonfall/dock/attach", Empty)
        self.detach_pub = gz_node.advertise("/moonfall/dock/detach", Empty)
        self.state = ""
        self.received = 0.
        gz_node.subscribe(StringMsg, "/moonfall/dock/state", self._cb)

    def _cb(self, msg):
        self.state = msg.data
        self.received = time.monotonic()

    def attach(self):
        self.attach_pub.publish(Empty())

    def detach(self):
        self.detach_pub.publish(Empty())


class SigmaDelta:
    """First-order sigma-delta per axis: a command below its axis floor becomes pulses of
    exactly the floor, so the mean over a few ticks equals the command; larger commands
    pass through and clear the residue."""

    def __init__(self, floor):
        self.floor = np.asarray(floor, dtype=float)
        self.acc = np.zeros_like(self.floor)

    def __call__(self, u):
        u = np.asarray(u, dtype=float)
        out = u.copy()
        small = np.abs(u) < self.floor
        self.acc[~small] = 0.0
        self.acc[small] += u[small]
        fire = small & (np.abs(self.acc) >= self.floor / 2)
        out[small] = 0.0
        out[fire] = np.sign(self.acc[fire]) * self.floor[fire]
        self.acc[fire] -= out[fire]
        return out


class Px4Offboard:
    """Offboard thrust_and_torque interface to one PX4 instance."""

    def __init__(self, node, ns, sysid, dither=False):
        p = f"/{ns}/fmu/in/"
        self.sysid = sysid
        self.dither = SigmaDelta(FLOOR) if dither else None
        self.mode = node.create_publisher(OffboardControlMode, p + "offboard_control_mode", QOS_IN)
        self.thr = node.create_publisher(VehicleThrustSetpoint, p + "vehicle_thrust_setpoint", QOS_IN)
        self.tq = node.create_publisher(VehicleTorqueSetpoint, p + "vehicle_torque_setpoint", QOS_IN)
        self.cmd = node.create_publisher(VehicleCommand, p + "vehicle_command", QOS_IN)
        self.status = None
        node.create_subscription(VehicleStatus, f"/{ns}/fmu/out/vehicle_status_v1", self._status, QOS_OUT)
        self.last = (np.zeros(3), np.zeros(3))

    def _status(self, m):
        self.status = m

    @property
    def armed(self):
        return self.status is not None and self.status.arming_state == 2

    @property
    def offboard(self):
        return self.status is not None and self.status.nav_state == 14

    def wrench(self, force_body, torque_body):
        """Body FLU force (N) and torque (N m) -> normalized FRD setpoints."""
        f = np.clip(np.asarray(force_body) / GAIN_F, -LIMIT_F, LIMIT_F)
        t = np.clip(np.asarray(torque_body) / GAIN_T, -LIMIT_T, LIMIT_T)
        self.last = (f * GAIN_F, t * GAIN_T)
        if self.dither is not None:
            u = self.dither(np.r_[f * [1, -1, -1], t * [1, -1, -1]])
            self.raw(u[:3], u[3:])
        else:
            self.raw(f * [1, -1, -1], t * [1, -1, -1])

    def raw(self, f_frd, t_frd):
        m = OffboardControlMode()
        m.thrust_and_torque = True
        self.mode.publish(m)
        a = VehicleThrustSetpoint()
        a.xyz = [float(v) for v in f_frd]
        self.thr.publish(a)
        b = VehicleTorqueSetpoint()
        b.xyz = [float(v) for v in t_frd]
        self.tq.publish(b)

    def command(self, c, p1=0.0, p2=0.0):
        m = VehicleCommand()
        m.command, m.param1, m.param2 = c, float(p1), float(p2)
        m.target_system, m.target_component = self.sysid, 1
        m.source_system, m.source_component, m.from_external = 1, 1, True
        self.cmd.publish(m)

    def arm_offboard(self):
        self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1, 6)
        self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1)

    def disarm(self):
        # 21196: force, the rover land detector never reports landed in orbit.
        self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0, 21196)
