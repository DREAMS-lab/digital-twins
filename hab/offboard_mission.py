#!/usr/bin/env python3
"""Point the hab payload through PX4 offboard.

Yaw is an attitude setpoint. The multicopter attitude controller allocates it
to the two reaction wheels. Camera pitch is DO_MOUNT_CONTROL into the PX4
gimbal module (mavlink v2 input still accepts it), which the gazebo gimbal
turns into the camera_pitch joint. 0 is horizontal. Travel is -90 (straight
down, the dreams-pod bottom imager) to +45 deg.

Without --track, from the moment the heading estimate settles:
  0..8 s   hold that heading, camera level
  after    that heading plus 90 deg, camera -20 deg

With --track <model>, yaw and pitch follow that model (the rover). Yaw is the
bearing, pitch is the elevation, clamped to the joint.

Usage:
  python3 offboard_mission.py --ns hab --world default --model hab_payload_2
  python3 offboard_mission.py --track earth_rover_1
  python3 offboard_mission.py --once          # exit after the step settles
"""
import argparse
import math
import os
import sys
import threading
import time

os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.model_pb2 import Model
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode

from px4_msgs.msg import OffboardControlMode, VehicleAttitude, VehicleAttitudeSetpoint
from px4_msgs.msg import VehicleCommand, VehicleCommandAck, VehicleStatus

QOS_IN = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=5)
QOS_OUT = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=5,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

PITCH_DOWN_DEG = -20.0
PITCH_MIN_DEG = -90.0
PITCH_MAX_DEG = 45.0
HOLD_S = 8.0
SETTLE_S = 10.0


def wrap(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def yaw_of(q):
    w, x, y, z = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quat_yaw(yaw):
    return [math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)]


def bearing(hab, rover):
    """NED yaw and camera pitch (deg) that put +X on the rover. None if too close.

    Gazebo is ENU. PX4 yaw is NED: 0 is north, positive is toward east,
    so the heading is atan2(east, north). Pitch is PX4's: positive nose up,
    so a rover below the lens is a negative angle.
    """
    dx = rover[0] - hab[0]
    dy = rover[1] - hab[1]
    # The lens is on the centerline, 0.24 m under the body origin.
    dz = rover[2] - (hab[2] - 0.24)
    horiz = math.hypot(dx, dy)
    if horiz < 0.3:
        return None
    yaw = math.atan2(dx, dy)
    pitch = math.degrees(math.atan2(dz, horiz))
    pitch = min(PITCH_MAX_DEG, max(PITCH_MIN_DEG, pitch))
    return yaw, pitch, horiz


def ned_yaw_of_model(q):
    """Gazebo model quaternion (x, y, z, w), FLU in ENU, to the nose's NED yaw."""
    x, y, z, w = q
    east = 1.0 - 2.0 * (y * y + z * z)
    north = 2.0 * (x * y + w * z)
    return math.atan2(east, north)


class Mission(Node):
    def __init__(self, ns, world, model, sysid, track):
        super().__init__("hab_offboard")
        self.ns = ns
        self.sysid = sysid
        self.world = world
        self.model = model
        self.track = track
        inn = f"/{ns}/fmu/in/"
        out = f"/{ns}/fmu/out/"
        self.mode_pub = self.create_publisher(OffboardControlMode, inn + "offboard_control_mode", QOS_IN)
        self.att_pub = self.create_publisher(VehicleAttitudeSetpoint, inn + "vehicle_attitude_setpoint", QOS_IN)
        self.cmd_pub = self.create_publisher(VehicleCommand, inn + "vehicle_command", QOS_IN)
        self.create_subscription(VehicleAttitude, out + "vehicle_attitude", self.on_att, QOS_OUT)
        self.create_subscription(VehicleStatus, out + "vehicle_status_v1", self.on_status, QOS_OUT)
        self.create_subscription(VehicleCommandAck, out + "vehicle_command_ack", self.on_ack, QOS_OUT)
        self.lock = threading.Lock()
        self.yaw = None
        self.px4_us = 0
        self.armed = False
        self.offboard = False
        self.pitch = None
        self.gz = GzNode()
        topic = f"/world/{world}/model/{model}/joint_state"
        if not self.gz.subscribe(Model, topic, self.on_joint):
            raise SystemExit(f"could not subscribe to {topic}")
        self.t0 = None
        self.yaw0 = None
        self.arm_wall = None
        self.arm_ticks = 0
        self.last_print = -1.0
        self.samples = []
        self.stamp = 0
        self.lost = None
        self.pitch_note = False
        self.hab_pos = None
        self.hab_q = None
        self.rover_pos = None
        self.aim = None
        self.lift_on = False
        self.lift_sent = 0
        self.arm_since = None
        self.lock_since = None
        self.lift_pub = self.gz.advertise(f"/model/{model}/lift_enable", Boolean)
        if track:
            topic = f"/world/{world}/dynamic_pose/info"
            if not self.gz.subscribe(Pose_V, topic, self.on_pose):
                raise SystemExit(f"could not subscribe to {topic}")

    def on_att(self, msg):
        with self.lock:
            self.yaw = yaw_of(msg.q)
            self.px4_us = int(msg.timestamp)

    def on_status(self, msg):
        with self.lock:
            self.armed = msg.arming_state == 2
            self.offboard = msg.nav_state == 14

    def on_ack(self, msg):
        if msg.command == VehicleCommand.VEHICLE_CMD_DO_MOUNT_CONTROL and msg.result != 0 and not self.pitch_note:
            self.pitch_note = True
            print(f"gimbal mount result {msg.result}", flush=True)

    def on_pose(self, msg):
        hab = None
        rover = None
        for pose in msg.pose:
            if pose.name == self.model:
                hab = (pose.position.x, pose.position.y, pose.position.z)
                hab_q = (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
            elif pose.name == self.track:
                rover = (pose.position.x, pose.position.y, pose.position.z)
        if hab is None and rover is None:
            return
        with self.lock:
            if hab is not None:
                self.hab_pos = hab
                self.hab_q = hab_q
            if rover is not None:
                self.rover_pos = rover

    def on_joint(self, msg):
        for joint in msg.joint:
            if joint.name == "camera_pitch":
                with self.lock:
                    self.pitch = joint.axis1.position
                return

    def command(self, command, p1=0.0, p2=0.0, p3=0.0, p4=0.0, p5=0.0, p6=0.0, p7=0.0):
        msg = VehicleCommand()
        msg.timestamp = self.now_us()
        msg.command = command
        msg.param1 = float(p1)
        msg.param2 = float(p2)
        msg.param3 = float(p3)
        msg.param4 = float(p4)
        msg.param5 = float(p5)
        msg.param6 = float(p6)
        msg.param7 = float(p7)
        msg.target_system = self.sysid
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.cmd_pub.publish(msg)

    def now_us(self):
        with self.lock:
            base = self.px4_us
        self.stamp = max(self.stamp + 1000, base)
        return self.stamp

    def setpoint(self, t):
        yaw = self.yaw0 if t < HOLD_S else wrap(self.yaw0 + math.pi / 2.0)
        pitch_deg = 0.0 if t < HOLD_S else PITCH_DOWN_DEG
        return yaw, pitch_deg

    def publish_attitude(self, yaw):
        mode = OffboardControlMode()
        mode.timestamp = self.now_us()
        mode.attitude = True
        self.mode_pub.publish(mode)
        att = VehicleAttitudeSetpoint()
        att.timestamp = self.now_us()
        att.q_d = quat_yaw(yaw)
        att.thrust_body = [0.0, 0.0, 0.0]
        self.att_pub.publish(att)

    def publish_pitch(self, pitch_deg):
        # param1 pitch, param2 roll, param3 yaw, all degrees. param7 selects
        # MAVLink targeting. The gimbal module owns the camera from this.
        self.command(
            VehicleCommand.VEHICLE_CMD_DO_MOUNT_CONTROL,
            pitch_deg,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            VehicleCommand.VEHICLE_MOUNT_MODE_MAVLINK_TARGETING,
        )

    def step(self):
        with self.lock:
            yaw = self.yaw
            pitch = self.pitch
            armed = self.armed
            offboard = self.offboard
        if yaw is None:
            return None
        if self.track:
            return self.track_step(yaw, pitch, armed, offboard)
        t = 0.0
        if armed and offboard:
            # The heading estimate steps once the magnetometer aligns. Follow it
            # for two seconds, then lock that heading as the hold.
            if self.arm_wall is None:
                self.arm_wall = time.monotonic()
            if self.t0 is None and time.monotonic() - self.arm_wall >= 2.0:
                self.t0 = time.monotonic()
                self.yaw0 = yaw
                print(
                    f"armed in offboard, hold {math.degrees(yaw):.0f} deg then +90 deg "
                    f"and camera {PITCH_DOWN_DEG:.0f} deg",
                    flush=True,
                )
            if self.t0 is None:
                self.yaw0 = yaw
            else:
                t = time.monotonic() - self.t0
        if self.yaw0 is None:
            self.yaw0 = yaw
        yaw_sp, pitch_deg = self.setpoint(t if self.t0 is not None else 0.0)
        self.publish_attitude(yaw_sp)
        self.publish_pitch(pitch_deg)
        self.consider_climb(armed, offboard, None)
        if self.t0 is None:
            self.arm_ticks += 1
            if self.arm_ticks % 10 == 0:
                self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1, 6)
                # 21196 forces arm. A balloon is never landed, so the land check would refuse.
                self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1, 21196)
            return None
        err = wrap(yaw_sp - yaw)
        pitch_err = None if pitch is None else math.degrees(pitch) - pitch_deg
        if t - self.last_print >= 1.0:
            self.last_print = t
            pitch_s = "  nan" if pitch is None else f"{math.degrees(pitch):6.1f}"
            perr_s = "  nan" if pitch_err is None else f"{pitch_err:6.1f}"
            print(
                f"t={t:5.1f}s  yaw={math.degrees(yaw):7.1f}  err={math.degrees(err):6.1f}  "
                f"pitch={pitch_s}  perr={perr_s}",
                flush=True,
            )
            self.samples.append((t, abs(math.degrees(err)), None if pitch_err is None else abs(pitch_err)))
        return t

    def track_step(self, yaw, pitch, armed, offboard):
        with self.lock:
            hab = self.hab_pos
            rover = self.rover_pos
        aim = bearing(hab, rover) if hab is not None and rover is not None else None
        self.aim = aim
        if aim is None:
            yaw_sp, pitch_deg, rng = yaw, 0.0, None
        else:
            yaw_sp, pitch_deg, rng = aim
            # The attitude controller regulates the PX4 yaw estimate. That
            # estimate runs a fixed offset from the nose, so a setpoint equal
            # to the geometric bearing leaves the camera beside the rover.
            # Command the estimate that puts the nose on the bearing.
            with self.lock:
                hab_q = self.hab_q
            if hab_q is not None:
                yaw_sp = wrap(yaw_sp + wrap(yaw - ned_yaw_of_model(hab_q)))
        err = wrap(yaw_sp - yaw)
        self.consider_climb(armed, offboard, err if aim is not None else None)
        self.publish_attitude(yaw_sp)
        self.publish_pitch(pitch_deg)
        if not (armed and offboard):
            self.arm_ticks += 1
            if self.arm_ticks % 10 == 0:
                self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1, 6)
                self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1, 21196)
            if self.t0 is None:
                return None
        elif self.t0 is None:
            self.t0 = time.monotonic()
            where = "waiting for the rover" if aim is None else f"range {rng:.0f} m"
            print(f"tracking {self.track}, {where}", flush=True)
        t = 0.0 if self.t0 is None else time.monotonic() - self.t0
        if self.t0 is None:
            return None
        pitch_err = None if pitch is None else math.degrees(pitch) - pitch_deg
        if t - self.last_print >= 1.0:
            self.last_print = t
            pitch_s = "  nan" if pitch is None else f"{math.degrees(pitch):6.1f}"
            perr_s = "  nan" if pitch_err is None else f"{pitch_err:6.1f}"
            rng_s = "  nan" if rng is None else f"{rng:5.0f}"
            print(
                f"t={t:5.1f}s  yaw={math.degrees(yaw):7.1f}  err={math.degrees(err):6.1f}  "
                f"pitch={pitch_s}  perr={perr_s}  range={rng_s} m",
                flush=True,
            )
        return t

    def consider_climb(self, armed, offboard, err):
        """Hover until the camera has held the rover, then let the balloon climb.

        The bottom camera can follow the rover to straight down. Holding the
        spawn height leaves it in frame while the heading settles, then the
        climb starts.
        """
        if self.lift_sent > 8:
            self.lift_on = True
            return
        now = time.monotonic()
        if not (armed and offboard):
            self.arm_since = None
            self.lock_since = None
            return
        if self.arm_since is None:
            self.arm_since = now
        if err is not None and abs(err) < math.radians(12.0):
            if self.lock_since is None:
                self.lock_since = now
        else:
            self.lock_since = None
        held = self.lock_since is not None and now - self.lock_since >= 75.0
        overdue = now - self.arm_since >= 120.0
        if self.track is None or held or overdue:
            self.release_lift()

    def release_lift(self):
        if self.lift_pub is None:
            return
        msg = Boolean()
        msg.data = True
        self.lift_pub.publish(msg)
        self.lift_sent += 1
        if self.lift_sent == 1:
            print("climb enabled", flush=True)


def nearest(samples, t_query):
    if not samples:
        return None
    return min(samples, key=lambda s: abs(s[0] - t_query))


def verdict(samples):
    hold = nearest(samples, 6.0)
    step = nearest(samples, HOLD_S + 8.0)
    ok = True
    for label, sample, yaw_lim, pitch_lim in (
        ("hold", hold, 15.0, 8.0),
        ("step", step, 15.0, 8.0),
    ):
        if sample is None or sample[2] is None:
            print(f"FAIL {label}: no sample", flush=True)
            ok = False
            continue
        good = sample[1] < yaw_lim and sample[2] < pitch_lim
        print(
            f"{'OK' if good else 'FAIL'} {label} t={sample[0]:.1f} "
            f"yaw_err={sample[1]:.1f} pitch_err={sample[2]:.1f}",
            flush=True,
        )
        ok = ok and good
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ns", default="hab")
    ap.add_argument("--world", default="default")
    ap.add_argument("--model", default="hab_payload_2")
    ap.add_argument("--sysid", type=int, default=3, help="PX4 MAV_SYS_ID (instance + 1)")
    ap.add_argument("--track", default="", help="Gazebo model to point the camera at")
    ap.add_argument("--once", action="store_true", help="exit after the step settles")
    args = ap.parse_args()
    rclpy.init()
    node = Mission(args.ns, args.world, args.model, args.sysid, args.track or None)
    what = f"tracking {args.track}" if args.track else "hold then step"
    print(f"hab offboard waiting for /{args.ns}/fmu/out/vehicle_attitude ({what})", flush=True)
    t_end = HOLD_S + SETTLE_S
    wall0 = time.monotonic()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            t = node.step()
            if args.once and t is not None and t >= t_end:
                ok = verdict(node.samples)
                sys.exit(0 if ok else 1)
            if args.once and node.t0 is None and time.monotonic() - wall0 > 90.0:
                print("FAIL never armed in offboard", flush=True)
                sys.exit(1)
            if node.t0 is not None and not (node.armed and node.offboard):
                node.lost = time.monotonic() if node.lost is None else node.lost
                if time.monotonic() - node.lost > 8.0:
                    print("FAIL left offboard", flush=True)
                    sys.exit(1)
            else:
                node.lost = None
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
