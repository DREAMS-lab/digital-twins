#!/usr/bin/env python3
"""Flight executor for the moonfall hopper on the Moon.

    in   /dreams/cmd      std_msgs/String
             takeoff [h]            release the pad latch and climb h m above the pad (default 3)
             goto x y z [yaw]       fly to a site-frame point (z is site height, yaw in rad)
             hold                   stop and hold here
             land                   return to the rover's pad, descend and latch
    out  /dreams/state    std_msgs/String, JSON at 2 Hz

The craft has sixteen nozzles and full 6-DOF authority, so it flies level and
translates sideways; its cameras keep their attitude. Control is a PD position
loop with lunar-gravity feed-forward and a PD attitude loop, sent to PX4 as
offboard thrust and torque (PX4 does the allocation).

Position feedback is PX4's own estimate (/dreams/fmu/out/vehicle_odometry). The
pad is found from the rover's estimate (/rover/fmu/out/vehicle_odometry): both
are in the site frame, which is what lets one vehicle land on the other without
GPS. The last centimetres are the latch's job (LinkAttacher seats the craft).
"""
import json
import math
import os

import numpy as np

os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")

from gz.msgs10.empty_pb2 import Empty  # noqa: E402
from gz.msgs10.stringmsg_pb2 import StringMsg  # noqa: E402
from gz.transport13 import Node as GzNode  # noqa: E402

import rclpy  # noqa: E402
from px4_msgs.msg import OffboardControlMode, VehicleThrustSetpoint, VehicleTorqueSetpoint  # noqa: E402
from rclpy.node import Node  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from lunar_common import G_MOON, QOS_IN, Px4, att_error, qconj, qrot, qyaw, site, wrap  # noqa: E402

MASS = 2.0
INERTIA = np.array([0.02167, 0.02167, 0.04])
# N (or N m) per unit of PX4 normalized setpoint, body FLU axes: the moonfall
# calibration (1 N nozzles) times this craft's 3 N nozzles.
GAIN_F = 3.0 * np.array([4.93, 4.95, 3.92])
GAIN_T = 3.0 * np.array([0.478, 0.481, 0.96])
LIMIT_F = 0.6
LIMIT_T = 0.5
KP, KD = 1.2, 2.0             # position loop (1/s^2, 1/s)
KI_Z = 0.4
KR, KW = 16.0, 8.0            # attitude loop
V_MAX = np.array([1.5, 1.5, 1.0])
RATE = 50.0


class Hopper(Node):
    def __init__(self):
        super().__init__("hopper_ctl")
        self.px4 = Px4(self, "dreams", 2)
        self.rover = Px4(self, "rover", 1)
        self.nest = np.array(site()["pad_nest"]["xyz"])
        self.mode_pub = self.create_publisher(OffboardControlMode, "/dreams/fmu/in/offboard_control_mode", QOS_IN)
        self.thr_pub = self.create_publisher(VehicleThrustSetpoint, "/dreams/fmu/in/vehicle_thrust_setpoint", QOS_IN)
        self.tq_pub = self.create_publisher(VehicleTorqueSetpoint, "/dreams/fmu/in/vehicle_torque_setpoint", QOS_IN)
        self.state_pub = self.create_publisher(String, "/dreams/state", 10)
        self.create_subscription(String, "/dreams/cmd", self.on_cmd, 10)
        self.gz = GzNode()
        self.attach_pub = self.gz.advertise("/lunar/pad/attach", Empty)
        self.detach_pub = self.gz.advertise("/lunar/pad/detach", Empty)
        self.pad = ""
        self.gz.subscribe(StringMsg, "/lunar/pad/state", self.on_pad)
        self.mode = "docked"
        self.target = None
        self.yaw_ref = 0.0
        self.iz = 0.0
        self.t_mode = 0.0
        self.ticks = 0
        self.height = 3.0
        self.note = ""
        self.create_timer(1.0 / RATE, self.tick)

    # ---- inputs ----
    def on_pad(self, msg):
        self.pad = msg.data

    def latched(self):
        return self.pad.lower().startswith("attach")

    def pad_point(self):
        """Nest position and rover yaw in the site frame, from the rover's estimate."""
        r = self.rover.pose
        if r is None:
            return None, None
        return r.p + qrot(r.q, self.nest), r.yaw

    def set_mode(self, mode, note=""):
        self.mode, self.note, self.t_mode = mode, note, self.ticks / RATE
        self.get_logger().info(f"{mode} {note}")

    def on_cmd(self, msg):
        words = msg.data.split()
        if not words:
            return
        cmd, args = words[0].lower(), words[1:]
        try:
            if cmd == "takeoff":
                if self.mode != "docked":
                    return self.set_mode(self.mode, "takeoff ignored: not docked")
                self.height = float(args[0]) if args else 3.0
                self.iz = 0.0
                self.set_mode("arming")
            elif cmd == "goto" and self.mode in ("fly", "land"):
                self.target = np.array([float(v) for v in args[:3]])
                if len(args) > 3:
                    self.yaw_ref = float(args[3])
                self.set_mode("fly", "goto")
            elif cmd == "hold" and self.mode in ("fly", "land"):
                self.target = self.px4.pose.p.copy()
                self.set_mode("fly", "hold")
            elif cmd == "land" and self.mode == "fly":
                self.set_mode("land", "return")
            else:
                self.set_mode(self.mode, f"{cmd} ignored in {self.mode}")
        except (ValueError, IndexError):
            self.set_mode(self.mode, f"bad command: {msg.data}")

    # ---- outputs ----
    def wrench(self, force_body, torque_body):
        f = np.clip(np.asarray(force_body) / GAIN_F, -LIMIT_F, LIMIT_F)
        t = np.clip(np.asarray(torque_body) / GAIN_T, -LIMIT_T, LIMIT_T)
        m = OffboardControlMode()
        m.thrust_and_torque = True
        self.mode_pub.publish(m)
        a = VehicleThrustSetpoint()
        a.xyz = [float(v) for v in f * [1, -1, -1]]       # FLU -> FRD
        self.thr_pub.publish(a)
        b = VehicleTorqueSetpoint()
        b.xyz = [float(v) for v in t * [1, -1, -1]]
        self.tq_pub.publish(b)

    def fly_to(self, target, yaw_ref, v_ff=np.zeros(3)):
        s = self.px4.pose
        e = target - s.p
        e = np.clip(e, -V_MAX * KD / KP, V_MAX * KD / KP)       # caps the approach speed
        self.iz = float(np.clip(self.iz + KI_Z * e[2] / RATE, -1.0, 1.0))
        acc = KP * e + KD * (v_ff - s.v) + np.array([0.0, 0.0, G_MOON + self.iz])
        force = qrot(qconj(s.q), MASS * acc)
        torque = INERTIA * (KR * att_error(s.q, qyaw(yaw_ref)) - KW * s.w)
        self.wrench(force, torque)

    def tick(self):
        self.ticks += 1
        now = self.ticks / RATE
        s = self.px4.pose
        if self.ticks % int(RATE / 2) == 0:
            self.publish_state()
        if s is None or self.mode == "docked":
            return
        pad, pad_yaw = self.pad_point()

        if self.mode == "arming":
            # Stream a wrench that carries the craft's weight, switch to offboard, arm, let go.
            self.wrench(qrot(qconj(s.q), np.array([0.0, 0.0, MASS * G_MOON])), np.zeros(3))
            if not (self.px4.armed and self.px4.offboard):
                if self.ticks % int(RATE) == 0:
                    self.px4.arm_offboard()
                if now - self.t_mode > 20.0:
                    self.set_mode("docked", "PX4 would not arm in offboard")
                return
            if self.latched():
                if self.ticks % int(RATE / 2) == 0:
                    self.detach_pub.publish(Empty())
                return
            self.yaw_ref = s.yaw
            self.target = s.p + np.array([0.0, 0.0, self.height])
            self.set_mode("fly", "takeoff")
            return

        if not (self.px4.armed and self.px4.offboard) and now - self.t_mode > 1.0:
            if self.latched():
                return self.set_mode("docked", "latched")
            if self.ticks % int(RATE) == 0:
                self.px4.arm_offboard()

        if self.mode == "fly":
            self.fly_to(self.target, self.yaw_ref)
            return

        if self.mode == "land":
            if pad is None:
                return self.fly_to(s.p, self.yaw_ref)
            if self.latched():
                self.wrench(np.zeros(3), np.zeros(3))
                self.px4.disarm()
                return self.set_mode("docked", "latched")
            rv = self.rover.pose.v
            horiz = float(np.hypot(*(pad[:2] - s.p[:2])))
            above = s.p[2] - pad[2]
            self.yaw_ref = pad_yaw
            yaw_ok = abs(wrap(pad_yaw - s.yaw)) < 0.15
            if horiz > 0.10 or not yaw_ok:
                # Come over the pad first, no lower than half a metre above it.
                goal = np.r_[pad[:2], pad[2] + max(above, 0.5)]
                self.note = "over pad"
            else:
                goal = np.r_[pad[:2], pad[2] + max(above - 0.25, -0.02)]      # sink at about 0.15 m/s
                self.note = "descend"
            self.fly_to(goal, pad_yaw, v_ff=np.r_[rv[:2], 0.0])
            if horiz < 0.08 and above < 0.06 and self.ticks % 5 == 0:
                self.attach_pub.publish(Empty())

    def publish_state(self):
        s = self.px4.pose
        pad, _ = self.pad_point()
        out = {"mode": self.mode, "note": self.note, "pad": self.pad,
               "armed": self.px4.armed, "offboard": self.px4.offboard}
        if s is not None:
            out["p"] = [round(float(v), 3) for v in s.p]
            out["yaw"] = round(s.yaw, 3)
            out["speed"] = round(float(np.linalg.norm(s.v)), 3)
        if self.target is not None:
            out["target"] = [round(float(v), 3) for v in self.target]
        if pad is not None:
            out["pad_point"] = [round(float(v), 3) for v in pad]
        self.state_pub.publish(String(data=json.dumps(out)))


def main():
    rclpy.init()
    rclpy.spin(Hopper())


if __name__ == "__main__":
    main()
