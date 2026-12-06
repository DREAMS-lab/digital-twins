#!/usr/bin/env python3
"""Dock xudrone under otter_k while the boat spins in place ("Interstellar docking").

The hull matches the boat's turn on a circle below it, nose locked to the
boat's heading, then slides that circle under the nest while it rises and
latches as it passes through the weld gate. A pass that does not latch comes
round again one boat turn later. Geometry and stages: spin_dock_geom.

Guidance (UDRONE_SPINDOCK_VISION, default 1):
  vision  The boat's pose and yaw rate are the up camera's (spin_vision: the
          pontoon outline and decoded tags, tracked at a constant yaw rate).
          The hull flies in its estimator's frame with its depth from the
          pressure sensor (Gazebo's depth stands in for it); the boat's
          telemetry (Gazebo's boat pose stands in for it) is used only to get
          under the boat and to tell which way round the outline is. The
          matched stages need a camera track. Gazebo is read otherwise only
          to grade: the camera's error and the true weld gate at each ATTACH.
  gazebo  The guide works on the Gazebo poses of both vehicles, as first flown.
With UDRONE_SPINDOCK_QP (default 1) the matched stages fly a receding-horizon
plan (spin_dock_qp, OSQP) that keeps the boat in the up camera's view.
Coral command type ``spin_dock``; the boat side is ``spin``.
If the latch is already attached the behaviour reports landed.
"""
from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import time
from collections import Counter, deque

sys.path.insert(0, os.environ.get("UDRONE_SRC", "/root/udrone_boat/src"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from patterns import world_offset_to_path
from rendezvous_geom import boat_yaw, cone_state
from spin_dock_geom import SpinDockGuide, SpinDockParams, YawRate, preview, wrap_pi
from spin_dock_hud import draw as draw_spin_dock_hud
from spin_dock_hud import tube_of
from spin_dock_qp import TUBE_R_XY
from spin_vision import UpCamera, VisionBoat, quat_matrix
from track_geom import BaselineVelocity
from udrone_sinusoidal_controller import UdroneHelixController, spin_until_done

try:
    from apriltag_msgs.msg import AprilTagDetectionArray
except ImportError:
    AprilTagDetectionArray = None
try:
    from spin_dock_qp import SpinDockQP
except ImportError:
    SpinDockQP = None

DOCK_TOPIC = "/udrone_dock/command"
ATTACH_RETRY_S = 1.5
DEPTH_I_PASS_N = 0.8        # cap on the learned depth trim while under the boat
VERDICT_PATH = os.environ.get("UDRONE_SPINDOCK_VERDICT", "/tmp/coral_spin_dock_verdict.json")
IMAGE_TOPIC = os.environ.get("UDRONE_SPINDOCK_IMAGE", "/xudrone/camera_up/image")
INFO_TOPIC = os.environ.get("UDRONE_SPINDOCK_INFO", "/xudrone/camera_up/camera_info")
DET_TOPIC = os.environ.get("UDRONE_SPINDOCK_DET", "/xudrone/detections_up")
FRAME_LAG_S = 0.1           # an up-camera frame shows the poses this much before its stamp
POSE_MATCH_S = 0.15


def _env(name, default):
    """Environment override in the type of the default (5.0 for an int is 5)."""
    raw = os.environ.get(name, "")
    if raw == "":
        return default
    if isinstance(default, int):
        return int(float(raw))
    return type(default)(raw)


def params_from_env() -> SpinDockParams:
    d = SpinDockParams()
    return SpinDockParams(
        radius_m=_env("UDRONE_SPINDOCK_RADIUS", d.radius_m),
        below_entry_m=_env("UDRONE_SPINDOCK_BELOW", d.below_entry_m),
        below_end_m=_env("UDRONE_SPINDOCK_PASS_BELOW", d.below_end_m),
        slide_turns=_env("UDRONE_SPINDOCK_SLIDE_TURNS", d.slide_turns),
        direction=_env("UDRONE_SPINDOCK_DIRECTION", d.direction),
        match_s=_env("UDRONE_SPINDOCK_MATCH_S", d.match_s),
        wait_spin_s=_env("UDRONE_SPINDOCK_WAIT_SPIN", d.wait_spin_s),
        max_passes=_env("UDRONE_SPINDOCK_MAX_PASSES", d.max_passes),
        budget_s=_env("UDRONE_SPINDOCK_BUDGET", d.budget_s),
    )


def _q(v):
    v = sorted(v)
    if not v:
        return None
    return {"median": round(v[len(v) // 2], 3), "p90": round(v[min(len(v) - 1, int(0.9 * len(v)))], 3),
            "n": len(v)}


class UdroneSpinDock(UdroneHelixController):
    def __init__(self, **kwargs):
        self.guide = SpinDockGuide(params_from_env())
        self.vision = VisionBoat() if _env("UDRONE_SPINDOCK_VISION", 1) else None
        self.guide.vision_required = self.vision is not None
        qp_note = "off"
        if _env("UDRONE_SPINDOCK_QP", 1):
            if SpinDockQP is None:
                qp_note = "unavailable (no osqp)"
            else:
                try:
                    self.guide.qp = SpinDockQP(view=self.vision is not None)
                    qp_note = "on"
                except RuntimeError as ex:
                    qp_note = f"unavailable ({ex})"
        self._pose_buf = deque(maxlen=400)   # (sim_t, nav position, attitude matrix)
        self._gz_last = None
        self._truth_rate = YawRate()
        self._vis_kinds = Counter()
        self._vis_err = {"pos": [], "yaw": [], "omega": []}
        self._track_ticks = Counter()
        self._stage_ticks = Counter()
        self._locked_prev = False
        self._attach_truth = None
        self._attach_truths = []
        self._hud_state = None
        self._hud_cam = UpCamera()
        self._tube_n = self._tube_out = 0
        self._tube_in = False
        self._tube_max = (0.0, 0.0)
        p = self.guide.p
        self.hud_task = "interstellar dock"
        kwargs.setdefault("duration_s", p.budget_s + 30.0)
        kwargs.setdefault("radius", 0.1)
        kwargs.setdefault("omega", 0.1)
        kwargs.setdefault("x_rate", 0.2)
        kwargs.setdefault("z0", -1.0)
        super().__init__(**kwargs)
        self.hud_preview = False
        self.elev_from_command = True
        self._des = None
        self._vel = (0.0, 0.0, 0.0)
        self._acc = (0.0, 0.0, 0.0)
        self._boat = None
        self._boat_vel = BaselineVelocity()
        self._est_off = (0.0, 0.0, 0.0)     # control pose minus Gazebo pose
        self._est_off_max = 0.0
        self._landed = False
        self._attach_t = 0.0
        self._attach_proc = None
        self._attach_n = 0
        self._attach_cone = None
        self._log_t = 0.0
        if self.vision is not None:
            self.create_subscription(Image, IMAGE_TOPIC, self._on_image, qos_profile_sensor_data)
            self.create_subscription(CameraInfo, INFO_TOPIC, self._on_info, qos_profile_sensor_data)
            if AprilTagDetectionArray is not None:
                self.create_subscription(AprilTagDetectionArray, DET_TOPIC, self._on_tags,
                                         qos_profile_sensor_data)
        self.get_logger().info(
            f"spin dock: circle r={p.radius_m:g} m, match {p.below_entry_m:g} m below the nest, "
            f"pass {p.below_end_m:g} m below, slide over {p.slide_turns:g} turn, "
            f"budget={p.budget_s:g}s, guidance={'vision' if self.vision else 'gazebo'}, qp={qp_note}"
        )
        print(f"SPINDOCK_GUIDANCE {'vision' if self.vision else 'gazebo'} qp={qp_note}", flush=True)

    # ---- camera ------------------------------------------------------------
    def _pose_at(self, t):
        best = None
        for rec in reversed(self._pose_buf):
            d = abs(rec[0] - t)
            if best is None or d < best[0]:
                best = (d, rec)
            elif d > best[0]:
                break
        return best[1] if best is not None and best[0] <= POSE_MATCH_S else None

    def _on_info(self, m):
        self.vision.cam.set_intrinsics(list(m.k))

    def _on_image(self, m):
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        rec = self._pose_at(t - FRAME_LAG_S)
        if rec is None or m.encoding not in ("rgb8", "bgr8"):
            return
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3]
        a = a.reshape(m.height, m.width, 3)
        if m.encoding == "rgb8":
            a = a[:, :, ::-1]
        self._vis_kinds["frames"] += 1
        k = self.vision.frame(t, a, rec[1], rec[2])
        if k:
            self._vis_kinds[k] += 1

    def _on_tags(self, m):
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        rec = self._pose_at(t - FRAME_LAG_S)
        if rec is None or not m.detections:
            return
        dets = [(int(d.id), [[float(c.x), float(c.y)] for c in d.corners]) for d in m.detections]
        k = self.vision.tags(t, dets, rec[1], rec[2])
        if k:
            self._vis_kinds["tag_" + k] += 1

    def _request_attach(self, cone):
        """Send ATTACH without blocking the control loop; retry while still in the gate."""
        if self._landed or time.time() < self._attach_t:
            return
        if self._attach_proc is not None and self._attach_proc.poll() is None:
            return
        self._attach_t = time.time() + ATTACH_RETRY_S
        self._attach_n += 1
        env = {**os.environ, "GZ_PARTITION": os.environ.get("GZ_PARTITION", "aquatic")}
        try:
            self._attach_proc = subprocess.Popen(
                ["gz", "topic", "-t", DOCK_TOPIC, "-m", "gz.msgs.StringMsg",
                 "-p", 'data: "ATTACH"'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=env,
            )
        except OSError as ex:
            print(f"SPINDOCK_ATTACH failed {ex}", flush=True)
            return
        g = self.guide.out or {}
        if self._gz_last is not None:
            ga, gb = self._gz_last
            tc = cone_state(ga[0], ga[1], gb[0], gb[1])
            self._attach_truth = {
                "range_m": round(tc["range"], 3), "lateral_m": round(tc["lateral"], 3),
                "yaw_deg": round(math.degrees(tc["yaw"]), 1), "tilt_deg": round(math.degrees(tc["tilt"]), 1),
                "weld": bool(tc["weld"]),
            }
            self._attach_truths.append(self._attach_truth)
        self._attach_cone = {
            "range_m": cone["range"], "lateral_m": cone["lateral"],
            "yaw_deg": math.degrees(cone["yaw"]), "tilt_deg": math.degrees(cone["tilt"]),
            "omega_dps": math.degrees(g.get("omega", 0.0)),
        }
        print(
            f"SPINDOCK_ATTACH try={self._attach_n} truth_weld="
            f"{None if self._attach_truth is None else self._attach_truth['weld']} range={cone['range']:.2f} "
            f"lateral={cone['lateral']:.2f} yaw={math.degrees(cone['yaw']):+.0f}deg "
            f"tilt={math.degrees(cone['tilt']):.0f}deg "
            f"omega={math.degrees(g.get('omega', 0.0)):+.1f}deg/s",
            flush=True,
        )

    def _keep_hud_state(self, sim_t, nav, R, g, gz_auv, gz_boat):
        """Hull pose the guide used this tick, the tube use, and Gazebo's boat in the guide's frame."""
        truth = None
        if gz_auv is not None and gz_boat is not None:
            truth = (float(nav[0]) + gz_boat[0][0] - gz_auv[0][0], float(nav[1]) + gz_boat[0][1] - gz_auv[0][1],
                     boat_yaw(gz_boat[1]))
        tube = tube_of(nav, self.vel, g)
        # invariance only claims "stays in once in": score from first entry per match, not the run-in
        if self.guide.stage not in ("match", "close"):
            self._tube_in = False
        elif tube is not None and not self._tube_in:
            self._tube_in = tube[0] <= 1.0 and tube[1] <= 1.0
        if tube is not None and self._tube_in:
            self._tube_n += 1
            self._tube_out += tube[0] > 1.0 or tube[1] > 1.0
            self._tube_max = (max(self._tube_max[0], tube[0]), max(self._tube_max[1], tube[1]))
        self._hud_state = {"t": sim_t, "nav": tuple(float(v) for v in nav), "R": R, "truth_boat": truth,
                           "tube": tube}

    def _hud_data(self):
        s = self._hud_state or {}
        cam = self.vision.cam if self.vision is not None else self._hud_cam
        cam_err = None
        if self._vis_err["pos"]:
            cam_err = (self._vis_err["pos"][-1], self._vis_err["yaw"][-1], self._vis_err["omega"][-1])
        return {
            "camera": "up" if self.guide.stage != "approach" else "front",
            "cam": cam, "nav": s.get("nav"), "R": s.get("R"), "t": s.get("t"),
            "truth_boat": s.get("truth_boat"), "tube": s.get("tube"),
            "g": self.guide.out, "vision": self.vision, "cam_err": cam_err,
            "qp_stats": None if self.guide.qp is None else self.guide.qp.stats,
            "nominal_resets": self.guide.nominal_resets,
        }

    def _control(self, tm, auv, boat):
        if self.latch.state == "attached":
            if not self._landed:
                print(
                    f"SPINDOCK_LANDED after {self._attach_n} ATTACH, "
                    f"{self.guide.turns_matched():.2f} boat turns since the spin was matched",
                    flush=True,
                )
            self._landed = True
        elif boat is not None and self.vision is not None:
            self._control_vision(tm, auv, boat)
        elif boat is not None:
            self._boat = boat
            boat_v = self._boat_vel.update(tm, boat[0][0], boat[0][1])
            # Where the hull is in Gazebo, the frame the boat's pose is in.
            # auv is the control pose (the estimator, checked against Gazebo).
            true_pos = auv[0]
            fresh, _sim_t, (gz_auv, _gz_boat) = self.gz.read(self.gz_model, self.boat_model)
            if fresh and gz_auv is not None:
                true_pos = gz_auv[0]
            self._est_off = tuple(float(auv[0][i]) - float(true_pos[i]) for i in range(3))
            self._est_off_max = max(self._est_off_max, math.dist(auv[0], true_pos))
            g = self.guide.step(tm, true_pos, auv[1], self.vel, boat[0], boat[1], boat_v)
            for line in g["events"]:
                print(line, flush=True)
            self._des = tuple(g["point"][i] + self._est_off[i] for i in range(3))
            self._vel, self._acc = g["vel"], g["acc"]
            self._keep_hud_state(_sim_t, true_pos, quat_matrix(auv[1]), g, None, None)
            self.yaw_hold = g["yaw_hold"]
            self.pitch_limit = g["pitch_limit"]
            if g["stage"] in ("close", "orbit"):
                # The depth trim learned on the way in is thrust along a
                # pitched nose; under the boat keep it small.
                self.depth_i = max(-DEPTH_I_PASS_N, min(DEPTH_I_PASS_N, self.depth_i))
            if g["attach"]:
                self._request_attach(g["cone"])
            if self.guide.failed and not self.failed:
                self._fail(self.guide.failed)
            if time.time() >= self._log_t:
                self._log_t = time.time() + 2.0
                c = g["cone"]
                print(
                    f"SPINDOCK {g['stage']} omega={math.degrees(g['omega']):+.1f}deg/s "
                    f"slide={g['slide']:.2f} below={g['below_hull']:.2f}/{g['below']:.2f} "
                    f"err={g['err']:.2f} range={c['range']:.2f} lateral={c['lateral']:.2f} "
                    f"yaw={math.degrees(g['yaw_rel']):+.0f}deg passes={self.guide.passes} "
                    f"z_trim={g['z_trim']:+.2f} est_off_z={self._est_off[2]:+.2f}",
                    flush=True,
                )
        return UdroneHelixController._control(self, tm, auv, boat)

    def _control_vision(self, tm, auv, boat):
        """One tick on the camera's boat (or the boat's telemetry before the camera has it)."""
        fresh, sim_t, (gz_auv, gz_boat) = self.gz.read(self.gz_model, self.boat_model)
        if not fresh or gz_auv is None or sim_t is None:
            return
        # Pressure depth (Gazebo's stands in); the horizontal is the estimator's own.
        nav = (float(auv[0][0]), float(auv[0][1]), float(gz_auv[0][2]))
        self._pose_buf.append((float(sim_t), nav, quat_matrix(auv[1])))
        if gz_boat is not None:
            self._gz_last = (gz_auv, gz_boat)
            if self.vision.boat_z is None:
                self.vision.boat_z = float(gz_boat[0][2])
        self.vision.hint(sim_t, boat[0][0], boat[0][1], boat_yaw(boat[1]))
        vp = self.vision.pose(sim_t)
        if vp is not None:
            b_pos, b_q, omega = vp
            boat_v = (0.0, 0.0, 0.0)
        else:
            b_pos, b_q, omega = boat[0], boat[1], None
            boat_v = self._boat_vel.update(tm, boat[0][0], boat[0][1])
        if bool(vp) != self._locked_prev:
            self._locked_prev = bool(vp)
            sig = self.vision.trk.sigma()
            print(f"SPINDOCK_VISION {'LOCK' if vp else 'LOST'} stage={self.guide.stage} "
                  f"frames={self._vis_kinds['frames']} acquired={self.vision.acquired}"
                  + (f" sig_pos={sig[0]:.2f} sig_yaw={math.degrees(sig[1]):.1f}deg" if sig else ""),
                  flush=True)
        self._boat = (b_pos, b_q)
        self._est_off = (0.0, 0.0, float(auv[0][2]) - nav[2])
        self._est_off_max = max(self._est_off_max, abs(self._est_off[2]))
        g = self.guide.step(tm, nav, auv[1], self.vel, b_pos, b_q, boat_v, omega=omega,
                            vision=vp is not None)
        stage = g["stage"]
        self._stage_ticks[stage] += 1
        if vp is not None:
            self._track_ticks[stage] += 1
        # Grade the camera against Gazebo: the boat relative to the hull, heading, yaw rate.
        if gz_boat is not None:
            true_rate = self._truth_rate.update(sim_t, boat_yaw(gz_boat[1]))
            if vp is not None and stage in ("match", "close", "orbit"):
                rel_v = (b_pos[0] - nav[0], b_pos[1] - nav[1])
                rel_t = (gz_boat[0][0] - gz_auv[0][0], gz_boat[0][1] - gz_auv[0][1])
                self._vis_err["pos"].append(math.hypot(rel_v[0] - rel_t[0], rel_v[1] - rel_t[1]))
                self._vis_err["yaw"].append(abs(math.degrees(wrap_pi(boat_yaw(b_q) - boat_yaw(gz_boat[1])))))
                self._vis_err["omega"].append(abs(math.degrees(omega - true_rate)))
        for line in g["events"]:
            print(line, flush=True)
        self._des = tuple(g["point"][i] + self._est_off[i] for i in range(3))
        self._vel, self._acc = g["vel"], g["acc"]
        self._keep_hud_state(sim_t, nav, quat_matrix(auv[1]), g, gz_auv, gz_boat)
        self.yaw_hold = g["yaw_hold"]
        self.pitch_limit = g["pitch_limit"]
        if stage in ("close", "orbit"):
            self.depth_i = max(-DEPTH_I_PASS_N, min(DEPTH_I_PASS_N, self.depth_i))
        if g["attach"]:
            self._request_attach(g["cone"])
        if self.guide.failed and not self.failed:
            self._fail(self.guide.failed)
        if time.time() >= self._log_t:
            self._log_t = time.time() + 2.0
            c = g["cone"]
            age = self.vision.trk.age(sim_t)
            qp = g.get("qp") or {}
            tube = (self._hud_state or {}).get("tube")
            err = ""
            if self._vis_err["pos"]:
                err = (f" cam_err=({self._vis_err['pos'][-1]:.2f}m,{self._vis_err['yaw'][-1]:.1f}deg,"
                       f"{self._vis_err['omega'][-1]:.1f}dps)")
            print(
                f"SPINDOCK {stage} omega={math.degrees(g['omega']):+.1f}deg/s "
                f"slide={g['slide']:.2f} below={g['below_hull']:.2f}/{g['below']:.2f} "
                f"err={g['err']:.2f} range={c['range']:.2f} lateral={c['lateral']:.2f} "
                f"yaw={math.degrees(g['yaw_rel']):+.0f}deg passes={self.guide.passes} "
                f"z_trim={g['z_trim']:+.2f} est_off_z={self._est_off[2]:+.2f} "
                f"cam={'track' if vp else 'none'} age={'-' if age is None else f'{age:.1f}'}s "
                f"kinds={dict(self._vis_kinds)}"
                + (f" qp_slack={qp['slack']:.2f} qp_ms={qp['ms']:.1f} qp_it={qp['iter']}" if qp else "")
                + (f" tube=({tube[0]:.2f},{tube[1]:.2f})" if tube else "") + err,
                flush=True,
            )

    def _helix(self, tm: float):
        if self._des is None or self.anchor is None:
            z = self._prev[1][2] if self._prev else -1.0
            return (0.0, 0.0, z), (0.0, 0.0, 0.0)
        x0, y0, yaw0 = self.anchor
        fwd, left = world_offset_to_path(self._des[0] - x0, self._des[1] - y0, yaw0)
        c, s = math.cos(yaw0), math.sin(yaw0)
        vx, vy, vz = self._vel
        ax, ay, az = self._acc
        return (
            (fwd, left, self._des[2]),
            (c * vx + s * vy, -s * vx + c * vy, vz),
            (c * ax + s * ay, -s * ax + c * ay, az),
        )

    def _hud_layers(self):
        out = UdroneHelixController._hud_layers(self)
        g = self.guide.out
        stage = self.guide.stage
        out["camera"] = "front" if stage == "approach" else "up"
        out["stage"] = "latched" if self._landed else stage
        if g is None or self._boat is None:
            return out
        c = g["cone"]
        out["lines"].append(
            f"otter_k {math.degrees(g['omega']):+.1f} deg/s  matched {self.guide.turns_matched():.2f} turn  "
            f"passes {self.guide.passes}  attach tries {self._attach_n}"
        )
        out["lines"].append(
            f"{'WELD GATE' if c['weld'] else 'closing'}  range {c['range']:.2f} m  "
            f"lateral {c['lateral']:.2f} m  yaw {math.degrees(c['yaw']):+.0f}deg  "
            f"tilt {math.degrees(c['tilt']):.0f}deg"
        )
        color = (255, 255, 255) if c["weld"] else (0, 200, 255)
        out["paths"].append({
            "pts": preview(self._boat[0], self.guide), "color": color, "width": 2,
            "label": "matched spin" if stage in ("approach", "match") else "pass",
        })
        out["markers"].append({"pos": c["nest"], "label": "nest", "color": color, "shape": "circle"})
        if self.vision is not None:
            out["lines"].append(
                f"camera {'TRACK' if g.get('vision') else 'no track'}  "
                f"frames {self._vis_kinds['frames']}  pontoon fits {self._vis_kinds['P']}  "
                f"tags {self._vis_kinds['tag_T'] + self._vis_kinds['tag_A']}"
                + (f"  qp slack {g['qp']['slack']:.2f}" if g.get("qp") else ""))
        if g.get("qp_plan"):
            out["paths"].append({"pts": g["qp_plan"], "color": (255, 160, 0), "width": 2, "label": "plan"})
            # The SDP tube around the point the controller is given (map inset).
            pz = g["point"]
            ring = [(pz[0] + TUBE_R_XY * math.cos(a), pz[1] + TUBE_R_XY * math.sin(a), pz[2])
                    for a in (2.0 * math.pi * k / 24 for k in range(24))]
            out["paths"].append({"pts": ring, "color": (255, 150, 60), "width": 1, "closed": True,
                                 "fill": True, "fill_alpha": 0.15})
        data = self._hud_data()
        out["draw"] = lambda img, _proj, _clip: draw_spin_dock_hud(img, data)
        if self._des is not None:
            out["markers"].append({"pos": self._des, "label": "goal", "color": (0, 200, 255)})
        return out

    def _finished(self, tm: float) -> bool:
        return bool(self._landed or self.failed)

    def verdict(self, ok, why):
        g = self.guide
        return {
            "pass": bool(ok), "why": why, "stage": g.stage,
            "turns_matched": round(g.turns_matched(), 3),
            "passes_missed": g.passes, "pass_miss_m": g.stats["pass_miss_m"],
            "goarounds": g.goarounds, "attach_tries": self._attach_n,
            "matched_s": g.stats["matched_s"], "close_s": g.stats["close_s"],
            "attach_s": g.stats["attach_s"], "attach": self._attach_cone,
            "z_trim_m": round(g._z_trim, 3), "est_off_max_m": round(self._est_off_max, 3),
            "radius_m": g.p.radius_m, "below_entry_m": g.p.below_entry_m,
            "below_end_m": g.p.below_end_m, "slide_turns": g.p.slide_turns,
            "guidance": "vision" if self.vision is not None else "gazebo",
            "qp": None if g.qp is None else dict(g.qp.stats, nominal_resets=g.nominal_resets),
            "tube": {"ticks": self._tube_n, "outside": self._tube_out,
                     "max_xy": round(self._tube_max[0], 3), "max_z": round(self._tube_max[1], 3)},
            "attach_truth": self._attach_truth, "attach_truths": self._attach_truths,
            "vision": None if self.vision is None else {
                "kinds": dict(self._vis_kinds), "acquired": self.vision.acquired,
                "reanchored": self.vision.reanchored, "near_frames": self.vision.near,
                "tracker_counts": dict(self.vision.trk.counts),
                "track_frac": {s: round(self._track_ticks[s] / n, 3)
                               for s, n in self._stage_ticks.items() if n},
                "err_pos_m": _q(self._vis_err["pos"]), "err_yaw_deg": _q(self._vis_err["yaw"]),
                "err_omega_dps": _q(self._vis_err["omega"]),
            },
        }


def main():
    rclpy.init()
    node = UdroneSpinDock()
    ok = False
    try:
        spin_until_done(node)
    finally:
        node.write_log("/tmp/coral_spin_dock_ctrl_log.txt")
        why = node.failed or "no samples"
        if node._landed and not node.failed:
            ok = True
            why = "latched under spinning otter_k"
        elif not node.failed:
            why = "did not latch under otter_k"
        try:
            with open(VERDICT_PATH, "w", encoding="utf-8") as f:
                json.dump(node.verdict(ok, why), f)
        except OSError as ex:
            print(f"verdict not written ({ex})", flush=True)
        print(f"SPIN_DOCK_BEHAVIOUR {'PASS' if ok else 'FAIL'} {why}", flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
