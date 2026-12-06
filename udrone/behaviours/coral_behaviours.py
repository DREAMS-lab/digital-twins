#!/usr/bin/env python3
"""CoRAL behaviour library for digital-twin-aquatic (Kiwanis Lake).

One ROS 2 node that turns typed JSON commands into dock / boat-goto / helix /
coverage actions and reports completion on matching event/status topics. This
is the twin-side executor layer that a future mission_supervisor can drive; it
is not the LLM.

Topics (std_msgs/String, JSON):
  /coral/command   in
  /coral/event     out
  /coral/status    out  (~1 Hz)

Commands:
  {"type":"dock","action":"attach"|"detach","id"?}
  {"type":"goto","east_m":..,"north_m":..,"relative_to":"current"|"world"|"heading",
   "arrive_m"?, "timeout_s"?, "id"?}
      current  = ENU offset from present pose (east_m → +X, north_m → +Y)
      world    = absolute ENU target at (east_m, north_m)
      heading  = body offset (north_m forward along yaw, east_m to starboard)
  {"type":"survey","width_m":20,"length_m":20,"swath_m"?, "heading_deg"?,
   "center_east_m"?, "center_north_m"?, "relative_to":"current"|"world",
   "until"?: "tag_detected", "arrive_m"?, "id"?}
  {"type":"circle","diameter_m"| "radius_m", "speed_mps"?, "laps"?,
   "direction"?: "ccw"|"cw", "center_east_m"?, "center_north_m"?,
   "through_pose"?: true, "id"?}
      Boat orbit at speed_mps (default 0.5). With through_pose (default when
      no centre given), the circle passes through the present pose and is
      tangent to the present heading — the Kiwanis mission placement.
      Events: accepted, circle_lap, circle_done / failed.
  {"type":"spin","yaw_rate_dps"?, "turns"?, "direction"?: "ccw"|"cw",
   "timeout_s"?, "id"?}
      Boat turns in place at yaw_rate_dps (default 10) for `turns` turns.
      PX4 offboard velocity mode with zero speed and a bearing that advances
      at the yaw rate. hold or abort stops it and disarms.
      Events: accepted, spin_turn, spin_done / failed.
  {"type":"helix","duration_s"?, "radius_m"?, "omega"?, "vx"?, "z0"?, "id"?}
  {"type":"swim","north_m"?, "east_m"?, "along_heading_m"?,
   "relative_to":"current"|"world"|"heading", "depth_m"?, "speed_mps"?,
   "arrive_m"?, "id"?}
      AUV straight leg on the helix force loop. current = ENU offset,
      world = absolute ENU, heading = along_heading_m forward and east_m
      to starboard. Rejected while the latch is attached. Depth defaults
      to the depth at arm time.
  {"type":"hoop","id"?}
      Search for the 1 m orange hula hoop with the front camera and swim
      through the opening. Rejected while the latch is attached.
  {"type":"track","duration_s"?, "standoff_m"?, "id"?}
      Hold under otter_k: the upward camera watches AprilTag 10 on the
      underside of the deck, and the force loop keeps a metre below it.
      Rejected while the latch is attached. Phrase: xudrone: track otter_k.
  {"type":"search_otter","power_pct"?, "id"?}
      Aft corridor under otter_k and lock deck tag 10 — does not latch.
      Chain with rendezvous to climb and ATTACH. Phrase: search for otter_k.
  {"type":"rendezvous","power_pct"?, "chase_mps"?, "climb_mps"?,
   "close_rate"?, "blend"?, "id"?}
      Search under otter_k with the upward camera, servo onto AprilTag 10
      on the deck, and latch into the nest. Phrase: xudrone: rendezvous with otter-k.
      power_pct (5–100) sets thrust authority and reference pace (smoother when lower).
      Optional chase_mps / climb_mps / close_rate / blend override the runner
      env (UDRONE_RDV_*) for CEM / RL candidates.
      If the latch is already attached, the behaviour reports landed.
      After search_otter, warm-starts under the nest (skips aft).
  {"type":"spin_dock","radius_m"?, "below_m"?, "pass_below_m"?, "slide_turns"?,
   "match_s"?, "direction"?, "max_passes"?, "budget_s"?, "power_pct"?, "id"?}
      Dock under otter_k while it spins in place (boat command: spin). The
      hull flies a circle under the boat with its nose locked to the boat's
      heading, slides the circle under the nest as it rises, and latches on
      the pass. Uses the simulator's boat pose, not a camera.
      If the latch is already attached, the behaviour reports landed.
  {"type":"coverage","width_m"?, "length_m"?, "swath_m"?, "layers"?,
   "z_top"?, "z_bottom"?, "speed_mps"?, "heading_deg"?,
   "center_east_m"?, "center_north_m"?, "until"?: "tag_detected",
   "plan"?: "map"|"lawnmower", "target"?: "bed"|"camera", "id"?}
      AUV 3D lawnmower (boustrophedon at several depths). Same force→hull
      loop as helix; path centred on thrust-on pose, or on world ENU centre.
      plan=map asks xudrone_mapper for a costmap-aware path over unmapped
      bed (or uncovered camera cells) and falls back to the lawnmower if
      the mapper does not answer.
      until tag_detected ends early when /coral/detections reports a tag
      (xudrone nadir camera + apriltag stack).
  {"type":"abort","id"?}
  {"type":"hold","id"?}          # disarm the boat if a goto is running

Events:
  {"type":"accepted"|"rejected"|"failed"|"arrived"|"survey_done"|"dock_done"|
   "helix_done"|"swim_done"|"hoop_done"|"track_done"|"search_otter_done"|
   "rendezvous_done"|"spin_dock_done"|"coverage_done"|"spin_turn"|"spin_done"|
   "aborted", "id", ...}

Status (1 Hz): busy, phase, latch, boat/auv pose, active_id, last_event.

Env: ROS_DOMAIN_ID=84, GZ_PARTITION=aquatic (set by run.sh).
"""
from __future__ import annotations

import json
import math
import os
import signal
import subprocess
import sys
import time
import uuid

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from std_msgs.msg import String
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleGlobalPosition,
    VehicleStatus,
)

try:
    from apriltag_msgs.msg import AprilTagDetectionArray
except ImportError:
    AprilTagDetectionArray = None

# Shared Gazebo helpers + detect_target live with the helix test module.
sys.path.insert(0, os.environ.get("UDRONE_SRC", "/root/udrone_boat/src"))
from udrone_sinusoidal_controller import (  # noqa: E402
    GZ_ENV,
    GzPoses,
    LatchState,
    baton_owner,
    detect_target,
    rpy_from_q,
)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from patterns import lawnmower  # noqa: E402
from shape_geom import cruise_speed  # noqa: E402
import maneuver_power as mp  # noqa: E402
import skill_registry  # noqa: E402

# Skill defaults live in registry/skills.yaml: command field > env > default.
_param = skill_registry.param
_default = skill_registry.default

NS_BOAT = "/otter_k/fmu"
FORCE_ARM = 21196.0
WORLD_ENU = "world"
REL_CURRENT = "current"
CMD_TOPIC = "/coral/command"
EVT_TOPIC = "/coral/event"
STS_TOPIC = "/coral/status"
DET_TOPIC = "/coral/detections"
BOAT_TAG_IDS = frozenset((10, 11, 12))
DOCK_CMD = "/udrone_dock/command"


def _new_id() -> str:
    return uuid.uuid4().hex[:10]


_BOAT_KINDS = {"goto", "survey", "circle", "spin"}
_BOAT_PHASES = ("goto", "survey", "circle", "spin")
_AUV_KINDS = {
    "dock", "helix", "shape", "swim", "hoop", "track", "search_otter",
    "rendezvous", "spin_dock", "coverage", "approach_tag", "approach",
}
_AUV_PHASES = {
    "dock", "helix", "shape", "swim", "hoop", "track", "search_otter",
    "rendezvous", "spin_dock", "coverage", "approach",
}
# Boat spin (offboard): the commanded bearing leads the hull by at most this.
SPIN_LEAD_MAX = math.radians(50.0)
SPIN_VERDICT = os.environ.get("UDRONE_SPINDOCK_VERDICT", "/tmp/coral_spin_dock_verdict.json")


class CoralBehaviours(Node):
    def __init__(self):
        super().__init__("coral_behaviours")
        # AUV steps hand the armed vehicle on (run_hold.py) instead of disarming.
        os.environ.setdefault("UDRONE_KEEP_ARMED", "1")
        self.registry = skill_registry.provenance()
        self.get_logger().info(f"skill registry {skill_registry.registry_dir()} {self.registry}")
        self.gz = GzPoses()
        self.latch = LatchState()
        self.boat_model = "heron_0"
        self.auv_model, self.auv_px4 = detect_target()
        self._auv_miss_ticks = 0

        pub_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.evt_pub = self.create_publisher(String, EVT_TOPIC, 10)
        self.sts_pub = self.create_publisher(String, STS_TOPIC, 10)
        self.create_subscription(String, CMD_TOPIC, self._on_command, 10)
        self.create_subscription(String, DET_TOPIC, self._on_detections, 10)
        # Live ENU refine while a tag is in view (hover_above analogue).
        self.create_subscription(String, "/coral/tracks", self._on_tracks, 10)
        # Raw apriltag arrays (sensor QoS): stop-on-tag without waiting for ENU
        # conversion. xudrone primary detections are the FRONT camera; down cam
        # is optional on /xudrone/detections_down.
        if AprilTagDetectionArray is not None:
            for topic in (
                "/xudrone/detections",
                "/xudrone/detections_down",
                "/otter_k/detections",
            ):
                self.create_subscription(
                    AprilTagDetectionArray, topic, self._on_apriltag_raw,
                    qos_profile_sensor_data,
                )

        self.boat_cmd = self.create_publisher(
            VehicleCommand, f"{NS_BOAT}/in/vehicle_command", pub_qos
        )
        self.boat_offboard = self.create_publisher(
            OffboardControlMode, f"{NS_BOAT}/in/offboard_control_mode", pub_qos
        )
        self.boat_traj = self.create_publisher(
            TrajectorySetpoint, f"{NS_BOAT}/in/trajectory_setpoint", pub_qos
        )
        self.boat_status = None
        self.boat_gpos = None
        self.boat_status_sub = None
        self.create_subscription(
            VehicleGlobalPosition,
            f"{NS_BOAT}/out/vehicle_global_position",
            lambda m: setattr(self, "boat_gpos", m),
            qos_profile_sensor_data,
        )

        self.phase = "idle"          # idle | dock | goto | survey | circle | spin | helix | swim | ... | hold
        self.active_id = None
        self.busy = False
        self.last_event = None
        self.reject_reason = None
        self.last_detection = None

        # goto state
        self._goto = None
        # survey state (lawnmower of gotos)
        self._survey = None
        # circle state (boat orbit)
        self._circle = None
        # spin state (boat turning in place)
        self._spin = None
        # dock state
        self._dock = None
        # AUV swim subprocess (helix / coverage / approach)
        self._helix_proc = None
        self._helix_meta = None
        self._auv_kind = None        # "helix" | "coverage" | "approach"
        self._boat_id = None
        self._auv_id = None
        self._auv_phase = None

        self.create_timer(0.1, self._tick)
        self.create_timer(1.0, self._publish_status)
        self.get_logger().info(
            f"coral behaviours up: auv={self.auv_model} px4={self.auv_px4} "
            f"cmd={CMD_TOPIC} evt={EVT_TOPIC} det={DET_TOPIC}"
        )

    # ---- messaging ------------------------------------------------------
    def _refresh_auv_target(self, force: bool = False):
        """Re-run detect_target after reset / late CoRAL spawn.

        detect_target() honours UDRONE_GZ_MODEL; clear a stale pin so a solo
        xudrone_0 guess made during bring-up can upgrade to xudrone_1.
        """
        if not force and self.auv_model.endswith("_1"):
            return False
        os.environ.pop("UDRONE_GZ_MODEL", None)
        os.environ.pop("UDRONE_PX4_INSTANCE", None)
        model, px4 = detect_target()
        if model != self.auv_model or int(px4) != int(self.auv_px4):
            self.get_logger().info(
                f"auv target refresh: {self.auv_model}/px4={self.auv_px4} "
                f"-> {model}/px4={px4}"
            )
            self.auv_model, self.auv_px4 = model, int(px4)
            return True
        return False

    def _emit(self, event: dict):
        event.setdefault("t_wall", time.time())
        self.last_event = event
        self.evt_pub.publish(String(data=json.dumps(event)))
        self.get_logger().info(f"event {event.get('type')} {event}")

    def _publish_status(self):
        fresh, sim_t, (boat, auv) = self.gz.read(self.boat_model, self.auv_model)
        if auv is None:
            self._auv_miss_ticks += 1
            if self._auv_miss_ticks >= 3:
                self._refresh_auv_target(force=True)
                fresh, sim_t, (boat, auv) = self.gz.read(self.boat_model, self.auv_model)
                self._auv_miss_ticks = 0
        else:
            self._auv_miss_ticks = 0
        boat_s = auv_s = None
        if boat is not None:
            (x, y, z), q = boat
            boat_s = {"x": x, "y": y, "z": z, "yaw": rpy_from_q(q)[2]}
        if auv is not None:
            (x, y, z), q = auv
            auv_s = {"x": x, "y": y, "z": z, "yaw": rpy_from_q(q)[2]}
        msg = {
            "busy": self.busy,
            "phase": self.phase,
            "latch": self.latch.state,
            "active_id": self.active_id,
            "boat": boat_s,
            "auv": auv_s,
            "auv_model": self.auv_model,
            "auv_holding": baton_owner(self.auv_model) is not None,
            "lanes": {
                "otter_k": (
                    "spin" if self._spin is not None else
                    "circle" if self._circle is not None else (
                        ("survey" if self._survey is not None else "goto")
                        if self._goto is not None else None
                    )
                ),
                "xudrone": self._auv_phase if (
                    self._helix_proc is not None or self.phase == "dock"
                ) else None,
            },
            "sim_t": sim_t if fresh else None,
            "last_event": (self.last_event or {}).get("type"),
            "last_detection": self.last_detection,
        }
        self.sts_pub.publish(String(data=json.dumps(msg)))

    def _on_detections(self, m: String):
        try:
            dets = json.loads(m.data)
        except ValueError:
            return
        if not dets:
            return
        rec = dets[0] if isinstance(dets, list) else dets
        if not isinstance(rec, dict):
            return
        self._handle_tag_sighting(rec)

    def _on_tracks(self, m: String):
        """Refresh last_detection from live ENU tracks (no until-stop side effects)."""
        try:
            dets = json.loads(m.data)
        except ValueError:
            return
        if not dets:
            return
        rec = dets[0] if isinstance(dets, list) else dets
        if not isinstance(rec, dict) or rec.get("e") is None or rec.get("n") is None:
            return
        rec = dict(rec)
        rec.setdefault("source", "tracks")
        self.last_detection = rec

    def _on_apriltag_raw(self, m):
        # Tags riding on otter_k (deck 10, pontoon sterns 11 / 12) are not a
        # survey or coverage find; the front camera sees them near the boat.
        d = next((x for x in m.detections if int(x.id) not in BOAT_TAG_IDS), None)
        if d is None:
            return
        # Pose estimate from current AUV/boat ENU (good enough for until-stop).
        n = e = None
        fresh, _, (boat, auv) = self.gz.read(self.boat_model, self.auv_model)
        pose = auv if (fresh and auv is not None) else (boat if (fresh and boat is not None) else None)
        if pose is not None:
            (x, y, z), _q = pose
            e, n = float(x), float(y)
        rec = {
            "label": f"apriltag {int(d.id)}", "id": int(d.id),
            "n": None if n is None else round(n, 1),
            "e": None if e is None else round(e, 1),
            "conf": 0.9, "alt_m": None, "source": "apriltag_raw",
        }
        self._handle_tag_sighting(rec)

    def _handle_tag_sighting(self, rec: dict):
        self.last_detection = rec
        if self.phase == "survey" and self._survey and self._survey.get("until") == "tag_detected":
            self.get_logger().info(f"survey stop: tag detected {rec}")
            self._finish_survey(tag_detected=True, detection=rec)
        elif (self.phase == "coverage" and self._helix_meta
              and self._helix_meta.get("until") == "tag_detected"):
            self.get_logger().info(f"coverage stop: tag detected {rec}")
            self._finish_coverage(tag_detected=True, detection=rec)

    # ---- command dispatch ----------------------------------------------
    def _on_command(self, m: String):
        try:
            cmd = json.loads(m.data)
        except ValueError:
            self._emit({"type": "rejected", "id": None, "reason": "command is not JSON"})
            return
        if not isinstance(cmd, dict) or "type" not in cmd:
            self._emit({"type": "rejected", "id": cmd.get("id") if isinstance(cmd, dict) else None,
                        "reason": "missing type"})
            return
        kind = str(cmd["type"]).lower()
        cid = cmd.get("id") or _new_id()
        cmd["id"] = cid

        if kind == "abort":
            self._abort(cid, reason=cmd.get("reason") or "abort")
            return
        if kind in ("reset", "reset_simulation", "sim_reset"):
            self._start_reset(cmd)
            return
        if self.busy and kind != "hold":
            boat_live = (
                self._goto is not None
                or self._circle is not None
                or self._spin is not None
                or self.phase in _BOAT_PHASES
            )
            auv_live = (
                (self._helix_proc is not None and self._helix_proc.poll() is None)
                or self.phase == "dock"
            )
            if kind in _BOAT_KINDS and boat_live:
                self._emit({"type": "rejected", "id": cid, "reason": f"busy ({self.phase})",
                            "command": kind})
                return
            if kind in _AUV_KINDS and auv_live:
                self._emit({"type": "rejected", "id": cid, "reason": f"busy ({self.phase})",
                            "command": kind})
                return
            if kind not in _BOAT_KINDS and kind not in _AUV_KINDS:
                self._emit({"type": "rejected", "id": cid, "reason": f"busy ({self.phase})",
                            "command": kind})
                return

        if kind == "dock":
            self._start_dock(cmd)
        elif kind == "goto":
            self._start_goto(cmd)
        elif kind == "survey":
            self._start_survey(cmd)
        elif kind == "circle":
            self._start_circle(cmd)
        elif kind == "spin":
            self._start_spin(cmd)
        elif kind == "helix":
            self._start_helix(cmd)
        elif kind == "shape":
            self._start_shape(cmd)
        elif kind == "swim":
            self._start_swim(cmd)
        elif kind == "hoop":
            self._start_hoop(cmd)
        elif kind == "track":
            self._start_track(cmd)
        elif kind == "search_otter":
            self._start_search_otter(cmd)
        elif kind == "rendezvous":
            self._start_rendezvous(cmd)
        elif kind == "spin_dock":
            self._start_spin_dock(cmd)
        elif kind == "coverage":
            self._start_coverage(cmd)
        elif kind in ("approach_tag", "approach"):
            self._start_approach_tag(cmd)
        elif kind == "hold":
            self._hold(cid)
        else:
            self._emit({"type": "rejected", "id": cid, "reason": f"unknown type {kind}"})

    def _auv_disarm(self):
        """Disarm the AUV and leave offboard. Same end state as a finished swim."""
        commander = os.environ.get(
            "UDRONE_PX4_COMMANDER",
            "/root/PX4-Autopilot/build/px4_sitl_default/bin/px4-commander",
        )
        if not os.path.isfile(commander):
            return
        inst = str(self.auv_px4)
        for args in (["disarm", "-f"], ["mode", "manual"]):
            try:
                subprocess.run(
                    [commander, "--instance", inst, *args],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=4,
                )
            except (OSError, subprocess.TimeoutExpired) as ex:
                self.get_logger().warning(f"auv disarm ({args[0]}) failed: {ex}")

    def _kill_auv_proc(self):
        if self._helix_proc is None or self._helix_proc.poll() is not None:
            return
        # SIGTERM asks the controller to disarm on its next tick. This call
        # does it too, in case the process is already stuck.
        self._auv_disarm()
        self._helix_proc.terminate()
        try:
            self._helix_proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self._helix_proc.kill()

    def _stop_holder(self) -> bool:
        """SIGTERM the hold runner keeping the AUV armed between steps; it disarms."""
        pid = baton_owner(self.auv_model)
        if pid is None:
            return False
        try:
            os.kill(pid, signal.SIGTERM)
        except OSError:
            return False
        self.get_logger().info(f"stopped the AUV hold runner pid {pid}")
        return True

    def _abort(self, cid, reason="abort"):
        # Capture the active skill id before clear so waiters on swim_done/etc.
        # see a terminal event (bridge also fails the multi-step plan).
        was_id = self.active_id
        was = self.phase
        self._kill_auv_proc()
        self._stop_holder()
        if self._spin is not None:
            # The spin is flown from here (offboard); it stops with any abort,
            # whichever lane the phase names.
            spin_id = self._boat_id
            self._stop_spin(disarm=True)
            if spin_id and spin_id not in (was_id, cid):
                self._emit({"type": "aborted", "id": spin_id, "was": "spin", "reason": reason})
        elif self.phase in ("goto", "survey", "circle") and self._boat_armed():
            self._boat_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                               param1=0.0, param2=FORCE_ARM)
        self._clear_job()
        if was_id and was_id != cid:
            self._emit({"type": "aborted", "id": was_id, "was": was, "reason": reason})
        self._emit({"type": "aborted", "id": cid, "was": was, "reason": reason})

    def _start_reset(self, cmd):
        """Restart the aquatic twin (simctl restart). Allowed even while busy.

        Spawns simctl in a new session so it outlives this node; emits reset_done
        immediately after kicking off (the desktop comes back after ~1–2 min).
        """
        cid = cmd["id"]
        reason = str(cmd.get("reason") or "reset")
        was = self.phase
        self._kill_auv_proc()
        self._stop_holder()
        self._spin = None
        self._clear_job()
        self._emit({"type": "accepted", "id": cid, "command": "reset",
                    "reason": reason, "was": was})
        simctl = os.environ.get("UDRONE_SIMCTL", "simctl")
        try:
            subprocess.Popen(
                [simctl, "restart"],
                start_new_session=True,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            self._emit({"type": "reset_done", "id": cid, "failed": None,
                        "message": "simctl restart started; desktop will return shortly",
                        "reason": reason})
        except Exception as ex:
            self._emit({"type": "reset_done", "id": cid, "failed": str(ex),
                        "reason": reason})
            self._emit({"type": "failed", "id": cid, "reason": f"reset failed: {ex}"})

    def _hold(self, cid):
        if self.phase == "survey":
            self._boat_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                               param1=0.0, param2=FORCE_ARM)
            self._finish_survey(tag_detected=False)
            return
        if self.phase == "circle":
            self._boat_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                               param1=0.0, param2=FORCE_ARM)
            self._emit({"type": "aborted", "id": self.active_id, "reason": "hold"})
            self._clear_job()
            self._emit({"type": "accepted", "id": cid, "command": "hold"})
            return
        if self.phase == "spin" and self._spin is not None:
            self._finish_spin(held=True)
            self._emit({"type": "accepted", "id": cid, "command": "hold"})
            return
        if self.phase == "goto":
            self._boat_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                               param1=0.0, param2=FORCE_ARM)
            self._emit({"type": "arrived", "id": self.active_id or cid, "held": True,
                        "east_m": None, "north_m": None})
            self._clear_job()
            return
        if self._helix_proc is not None and self._helix_proc.poll() is None:
            self._abort(cid, reason="hold")
            return
        if baton_owner(self.auv_model) is not None:
            # Operator hold must stop the inter-skill baton, not leave it armed.
            self._stop_holder()
            self._auv_disarm()
            self._emit({"type": "accepted", "id": cid, "command": "hold",
                        "note": "stopped hold runner and disarmed"})
            return
        self._emit({"type": "accepted", "id": cid, "command": "hold", "note": "nothing to hold"})

    def _clear_job(self):
        """Clear the lane that just finished. Keep the other vehicle running."""
        auv_live = self._helix_proc is not None or self.phase == "dock" or self._dock
        boat_live = (
            self._goto is not None or self._circle is not None or self._spin is not None
        )
        if self.phase in _BOAT_PHASES and (
            self._helix_proc is not None or self._auv_phase
        ):
            self._goto = None
            self._survey = None
            self._circle = None
            self._spin = None
            self._boat_id = None
            self.phase = self._auv_phase or "idle"
            self.active_id = self._auv_id
            self.busy = self.phase != "idle"
            return
        if self.phase in _AUV_PHASES and boat_live:
            self._helix_proc = None
            self._helix_meta = None
            self._auv_kind = None
            self._auv_id = None
            self._auv_phase = None
            self._dock = None
            if self._spin is not None:
                self.phase = "spin"
            elif self._circle is not None:
                self.phase = "circle"
            elif self._survey is not None:
                self.phase = "survey"
            else:
                self.phase = "goto"
            self.active_id = self._boat_id
            self.busy = True
            return
        self.phase = "idle"
        self.busy = False
        self.active_id = None
        self._goto = None
        self._survey = None
        self._circle = None
        self._spin = None
        self._dock = None
        self._helix_proc = None
        self._helix_meta = None
        self._auv_kind = None
        self._auv_id = None
        self._auv_phase = None
        self._boat_id = None

    # ---- dock -----------------------------------------------------------
    def _start_dock(self, cmd):
        action = str(cmd.get("action", "")).lower()
        if action not in ("attach", "detach"):
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "dock.action must be attach|detach"})
            return
        want = "attached" if action == "attach" else "detached"
        self._stop_holder()
        self.busy = True
        self.phase = "dock"
        self.active_id = cmd["id"]
        self._auv_id = cmd["id"]
        self._auv_phase = "dock"
        now = time.time()
        self._dock = {"want": want, "action": action,
                      "deadline": now + float(_param("dock", "timeout_s", cmd)),
                      "retry_s": float(_param("dock", "retry_s", cmd)),
                      "next_send": now, "sends": 0}
        self._emit({"type": "accepted", "id": cmd["id"], "command": "dock", "action": action})

    def _tick_dock(self):
        d = self._dock
        if self.latch.state == d["want"]:
            self._emit({"type": "dock_done", "id": self.active_id, "state": self.latch.state,
                        "action": d["action"], "sends": d["sends"]})
            self._clear_job()
            return
        if time.time() > d["deadline"]:
            self._emit({"type": "failed", "id": self.active_id,
                        "reason": f"dock {d['action']} timed out (latch={self.latch.state}, "
                                  f"sends={d['sends']})"})
            self._clear_job()
            return
        if time.time() >= d["next_send"]:
            rc = subprocess.run(
                ["gz", "topic", "-t", DOCK_CMD, "-m", "gz.msgs.StringMsg",
                 "-p", f'data: "{d["action"].upper()}"'],
                capture_output=True, text=True, timeout=10, env=GZ_ENV,
            ).returncode
            d["sends"] += 1
            d["next_send"] = time.time() + d["retry_s"]
            if rc != 0 and d["sends"] == 1:
                self._emit({"type": "failed", "id": self.active_id,
                            "reason": f"could not publish dock {d['action']}"})
                self._clear_job()

    # ---- boat goto ------------------------------------------------------
    def _start_goto(self, cmd):
        try:
            east = float(cmd.get("east_m", 0.0))
            north = float(cmd.get("north_m", 0.0))
        except (TypeError, ValueError):
            self._emit({"type": "rejected", "id": cmd["id"], "reason": "east_m/north_m must be numbers"})
            return
        rel = str(cmd.get("relative_to", REL_CURRENT)).lower()
        if rel not in (REL_CURRENT, WORLD_ENU, "absolute", "heading"):
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "relative_to must be current|world|heading"})
            return
        if rel == "absolute":
            rel = WORLD_ENU
        # Convenience: along_heading_m → heading-relative forward leg.
        if cmd.get("along_heading_m") is not None:
            rel = "heading"
            north = float(cmd["along_heading_m"])
            east = float(cmd.get("east_m", 0.0))
        arrive = float(_param("goto", "arrive_m", cmd))
        timeout = float(_param("goto", "timeout_s", cmd))
        self.busy = True
        self.phase = "goto"
        self.active_id = cmd["id"]
        self._boat_id = cmd["id"]
        self._goto = {
            "east": east, "north": north, "rel": rel,
            "arrive_m": arrive, "timeout_s": timeout,
            "sub": "wait", "t0": None, "target_xy": None, "target_ll": None,
            "next_send": 0.0, "arm_tries": 0, "forced_arm": False, "closest": float("inf"),
        }
        self._emit({"type": "accepted", "id": cmd["id"], "command": "goto",
                    "east_m": east, "north_m": north, "relative_to": rel})

    def _boat_command(self, command, **params):
        m = VehicleCommand()
        m.timestamp = 0
        m.command = command
        for k, v in params.items():
            setattr(m, k, float(v))
        m.target_system = int(self.boat_status.system_id) if self.boat_status else 1
        m.target_component = 1
        m.source_system = m.source_component = 1
        m.from_external = True
        self.boat_cmd.publish(m)

    def _boat_armed(self):
        return bool(self.boat_status and
                    self.boat_status.arming_state == VehicleStatus.ARMING_STATE_ARMED)

    def _find_boat_status_topic(self):
        names = [
            n for n, _ in self.get_topic_names_and_types()
            if n.startswith(f"{NS_BOAT}/out/vehicle_status") and self.count_publishers(n) > 0
        ]
        if not names:
            return
        topic = sorted(names)[-1]
        self.boat_status_sub = self.create_subscription(
            VehicleStatus, topic, lambda m: setattr(self, "boat_status", m),
            qos_profile_sensor_data,
        )
        self.get_logger().info(f"boat status topic {topic}")

    def _tick_goto(self):
        g = self._goto
        if self.boat_status_sub is None:
            self._find_boat_status_topic()
        fresh, sim_t, (boat, _) = self.gz.read(self.boat_model, self.auv_model)
        if not (fresh and boat is not None and self.boat_status and self.boat_gpos):
            return
        (bx, by, bz), bq = boat

        if g["sub"] == "wait":
            if g["rel"] == WORLD_ENU:
                tx, ty = g["east"], g["north"]
            elif g["rel"] == "heading":
                yaw = rpy_from_q(bq)[2]
                # north_m = forward along yaw, east_m = starboard (right).
                fwd, stbd = g["north"], g["east"]
                tx = bx + fwd * math.cos(yaw) - stbd * math.sin(yaw)
                ty = by + fwd * math.sin(yaw) + stbd * math.cos(yaw)
            else:
                # current: ENU offset from present pose.
                tx, ty = bx + g["east"], by + g["north"]
            g["target_xy"] = (tx, ty)
            d_e, d_n = tx - bx, ty - by
            lat, lon = float(self.boat_gpos.lat), float(self.boat_gpos.lon)
            g["target_ll"] = (
                lat + d_n / 111320.0,
                lon + d_e / (111320.0 * math.cos(math.radians(lat))),
            )
            g["t0"] = sim_t
            g["sub"] = "arm"
            self.get_logger().info(
                f"goto target ENU=({tx:.2f},{ty:.2f}) from ({bx:.2f},{by:.2f})"
            )

        t = sim_t - g["t0"]
        if g["sub"] == "arm":
            if self._boat_armed():
                g["sub"] = "go"
                g["next_send"] = 0.0
            elif t >= g["next_send"]:
                g["next_send"] = t + 1.5
                g["arm_tries"] += 1
                if g["arm_tries"] > 8:
                    self._emit({"type": "failed", "id": self.active_id,
                                "reason": "boat would not arm"})
                    self._clear_job()
                    return
                g["forced_arm"] = g["arm_tries"] > 2
                self._boat_command(
                    VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                    param1=1.0, param2=FORCE_ARM if g["forced_arm"] else 0.0,
                )
            return

        if g["sub"] == "go":
            d = math.dist((bx, by), g["target_xy"])
            g["closest"] = min(g["closest"], d)
            if not self._boat_armed():
                self._emit({"type": "failed", "id": self.active_id,
                            "reason": f"boat disarmed {d:.1f} m from target"})
                self._clear_job()
                return
            if d <= g["arrive_m"]:
                if self._survey is not None:
                    self._survey_advance_leg(bx, by, d, t)
                    return
                self._emit({
                    "type": "arrived", "id": self.active_id,
                    "east_m": bx, "north_m": by, "dist_m": d,
                    "elapsed_s": t,
                })
                # Leave the boat armed in Auto Loiter (surface_executor style);
                # an explicit hold/abort disarms.
                self._clear_job()
                return
            if t > g["timeout_s"]:
                self._emit({"type": "failed", "id": self.active_id,
                            "reason": f"goto timeout (closest {g['closest']:.1f} m)"})
                self._clear_job()
                return
            if t >= g["next_send"]:
                g["next_send"] = t + 1.0
                speed = g.get("speed_mps")
                self._boat_command(
                    VehicleCommand.VEHICLE_CMD_DO_REPOSITION,
                    param1=-1.0 if speed is None else float(speed),
                    param2=1.0, param4=math.nan,
                    param5=g["target_ll"][0], param6=g["target_ll"][1], param7=math.nan,
                )

    # ---- boat circle (orbit at commanded ground speed) ------------------
    def _start_circle(self, cmd):
        try:
            if cmd.get("radius_m") not in (None, ""):
                radius = float(cmd["radius_m"])
            elif cmd.get("diameter_m") not in (None, ""):
                radius = 0.5 * float(cmd["diameter_m"])
            else:
                raise ValueError("need radius_m or diameter_m")
            speed = float(_param("circle", "speed_mps", cmd))
            laps = float(_param("circle", "laps", cmd))
        except (TypeError, ValueError) as ex:
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": f"circle args: {ex}"})
            return
        if radius < 1.0 or speed <= 0.05 or laps <= 0.0:
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "circle needs radius>=1, speed>0.05, laps>0"})
            return
        direction = str(_param("circle", "direction", cmd)).lower()
        if direction not in ("ccw", "cw"):
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "circle.direction must be ccw|cw"})
            return
        fresh, _, (boat, _) = self.gz.read(self.boat_model, self.auv_model)
        if not (fresh and boat is not None):
            self._emit({"type": "rejected", "id": cmd["id"], "reason": "no boat pose yet"})
            return
        (bx, by, _), bq = boat
        yaw = rpy_from_q(bq)[2]
        ce = cmd.get("center_east_m", cmd.get("east_m"))
        cn = cmd.get("center_north_m", cmd.get("north_m"))
        through = cmd.get("through_pose")
        if through is None:
            through = ce is None and cn is None
        if through:
            # Tangent to present heading through present pose.
            # CCW: centre to port; CW: centre to starboard.
            sign = 1.0 if direction == "ccw" else -1.0
            ce = bx - sign * radius * math.sin(yaw)
            cn = by + sign * radius * math.cos(yaw)
        else:
            try:
                ce = float(ce if ce is not None else bx)
                cn = float(cn if cn is not None else by)
            except (TypeError, ValueError):
                self._emit({"type": "rejected", "id": cmd["id"],
                            "reason": "circle centre must be numbers"})
                return
        circ = 2.0 * math.pi * radius
        timeout = float(cmd.get(
            "timeout_s",
            max(120.0, 1.6 * laps * circ / max(speed, 0.05) + 30.0),
        ))
        self.busy = True
        self.phase = "circle"
        self.active_id = cmd["id"]
        self._boat_id = cmd["id"]
        self._circle = {
            "cx": ce, "cy": cn, "radius": radius, "speed_mps": speed,
            "laps": laps, "direction": direction, "sign": 1.0 if direction == "ccw" else -1.0,
            "timeout_s": timeout,
            "sub": "wait", "t0": None, "next_send": 0.0,
            "arm_tries": 0, "forced_arm": False,
            "theta0": None, "theta_last": None, "progress_rad": 0.0,
            "laps_done": 0, "path": [], "look_ahead_rad": math.radians(35.0),
        }
        self._emit({
            "type": "accepted", "id": cmd["id"], "command": "circle",
            "radius_m": radius, "diameter_m": 2.0 * radius,
            "speed_mps": speed, "laps": laps, "direction": direction,
            "center": {"east_m": ce, "north_m": cn},
            "through_pose": bool(through),
        })

    def _enu_to_ll(self, bx, by, tx, ty):
        lat, lon = float(self.boat_gpos.lat), float(self.boat_gpos.lon)
        d_e, d_n = tx - bx, ty - by
        return (
            lat + d_n / 111320.0,
            lon + d_e / (111320.0 * math.cos(math.radians(lat))),
        )

    def _boat_set_speed_lim(self, lim_mps: float):
        """Raise/lower RO_SPEED_LIM so DO_REPOSITION can track slow orbits."""
        commander = os.environ.get(
            "OTTER_PX4_PARAM",
            "/root/PX4-Autopilot/build/px4_sitl_default/bin/px4-param",
        )
        if not os.path.isfile(commander):
            return
        # Boat is PX4 instance 0 in the aquatic twin (AUV is often 1).
        inst = os.environ.get("OTTER_PX4_INSTANCE", "0")
        try:
            subprocess.run(
                [commander, "--instance", str(inst), "set", "RO_SPEED_LIM", f"{lim_mps:.3f}"],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=4,
            )
        except (OSError, subprocess.TimeoutExpired) as ex:
            self.get_logger().warning(f"RO_SPEED_LIM set failed: {ex}")

    def _tick_circle(self):
        c = self._circle
        if c is None:
            return
        if self.boat_status_sub is None:
            self._find_boat_status_topic()
        fresh, sim_t, (boat, _) = self.gz.read(self.boat_model, self.auv_model)
        if not (fresh and boat is not None and self.boat_status and self.boat_gpos):
            return
        (bx, by, bz), bq = boat
        if c["sub"] == "wait":
            c["t0"] = sim_t
            c["sub"] = "arm"
            # Allow commanded speed (plus a little) under the rover speed limit.
            self._boat_set_speed_lim(max(c["speed_mps"] * 1.15, 0.6))
            self.get_logger().info(
                f"circle centre ENU=({c['cx']:.2f},{c['cy']:.2f}) "
                f"R={c['radius']:.2f} v={c['speed_mps']:.2f}"
            )

        t = sim_t - c["t0"]
        if c["sub"] == "arm":
            if self._boat_armed():
                c["sub"] = "go"
                c["next_send"] = 0.0
                c["theta0"] = math.atan2(by - c["cy"], bx - c["cx"])
                c["theta_last"] = c["theta0"]
            elif t >= c["next_send"]:
                c["next_send"] = t + 1.5
                c["arm_tries"] += 1
                if c["arm_tries"] > 8:
                    self._emit({"type": "failed", "id": self.active_id,
                                "reason": "boat would not arm for circle"})
                    self._clear_job()
                    return
                c["forced_arm"] = c["arm_tries"] > 2
                self._boat_command(
                    VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                    param1=1.0, param2=FORCE_ARM if c["forced_arm"] else 0.0,
                )
            return

        if c["sub"] != "go":
            return
        if not self._boat_armed():
            self._emit({"type": "failed", "id": self.active_id,
                        "reason": "boat disarmed during circle"})
            self._clear_job()
            return

        theta = math.atan2(by - c["cy"], bx - c["cx"])
        dtheta = (theta - c["theta_last"] + math.pi) % (2.0 * math.pi) - math.pi
        # Progress only in the commanded sense.
        step = dtheta if c["sign"] > 0 else -dtheta
        if step < 0.0:
            step = 0.0
        c["progress_rad"] += step
        c["theta_last"] = theta
        r_now = math.hypot(bx - c["cx"], by - c["cy"])
        c["path"].append((t, bx, by, r_now))
        if len(c["path"]) > 5000:
            c["path"] = c["path"][-3000:]

        laps_done = int(c["progress_rad"] // (2.0 * math.pi))
        while c["laps_done"] < laps_done:
            c["laps_done"] += 1
            self._emit({
                "type": "circle_lap", "id": self.active_id,
                "lap": c["laps_done"], "laps": c["laps"],
                "radius_m": r_now, "elapsed_s": t,
            })

        if c["progress_rad"] >= c["laps"] * 2.0 * math.pi:
            # Score after a settle (first ~20 s / quarter lap is often short).
            settle = max(20.0, 0.25 * t)
            samples = [p for p in c["path"] if p[0] >= settle]
            if len(samples) < 5:
                samples = [p for p in c["path"] if p[0] >= 5.0] or c["path"]
            mean_r = sum(p[3] for p in samples) / max(1, len(samples))
            dist = 0.0
            for i in range(1, len(samples)):
                dist += math.hypot(samples[i][1] - samples[i - 1][1],
                                   samples[i][2] - samples[i - 1][2])
            dt = max(1e-3, samples[-1][0] - samples[0][0]) if len(samples) >= 2 else t
            mean_v = dist / dt
            self._emit({
                "type": "circle_done", "id": self.active_id,
                "laps": c["laps_done"], "elapsed_s": t,
                "mean_radius_m": mean_r, "mean_speed_mps": mean_v,
                "center": {"east_m": c["cx"], "north_m": c["cy"]},
                "radius_cmd_m": c["radius"], "speed_cmd_mps": c["speed_mps"],
            })
            self._clear_job()
            return

        if t > c["timeout_s"]:
            self._emit({"type": "failed", "id": self.active_id,
                        "reason": f"circle timeout after {c['laps_done']} laps "
                                  f"(progress {c['progress_rad']:.2f} rad)"})
            self._clear_job()
            return

        if t >= c["next_send"]:
            c["next_send"] = t + 0.4
            # Radial correction: carrot-only chase cuts inside; push the
            # setpoint out when the hull is short of the commanded radius.
            r_err = c["radius"] - r_now
            r_cmd = c["radius"] + 1.8 * r_err + 0.35
            r_cmd = max(0.75 * c["radius"], min(1.4 * c["radius"], r_cmd))
            target_theta = theta + c["sign"] * c["look_ahead_rad"]
            tx = c["cx"] + r_cmd * math.cos(target_theta)
            ty = c["cy"] + r_cmd * math.sin(target_theta)
            lat, lon = self._enu_to_ll(bx, by, tx, ty)
            self._boat_command(
                VehicleCommand.VEHICLE_CMD_DO_REPOSITION,
                param1=float(c["speed_mps"]), param2=1.0, param4=math.nan,
                param5=lat, param6=lon, param7=math.nan,
            )

    # ---- boat spin (turn in place) --------------------------------------
    def _start_spin(self, cmd):
        try:
            rate_dps = float(_param("spin", "yaw_rate_dps", cmd))
            turns = float(_param("spin", "turns", cmd))
        except (TypeError, ValueError) as ex:
            self._emit({"type": "rejected", "id": cmd["id"], "reason": f"spin args: {ex}"})
            return
        direction = str(_param("spin", "direction", cmd)).lower()
        if direction not in ("ccw", "cw"):
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "spin.direction must be ccw|cw"})
            return
        if not 1.0 <= rate_dps <= 30.0 or turns <= 0.0:
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "spin needs 1 <= yaw_rate_dps <= 30 and turns > 0"})
            return
        fresh, _, (boat, _) = self.gz.read(self.boat_model, self.auv_model)
        if not (fresh and boat is not None):
            self._emit({"type": "rejected", "id": cmd["id"], "reason": "no boat pose yet"})
            return
        timeout = _param("spin", "timeout_s", cmd)
        if timeout in (None, ""):
            timeout = max(120.0, 1.6 * turns * 360.0 / rate_dps + 30.0)
        self.busy = True
        self.phase = "spin"
        self.active_id = cmd["id"]
        self._boat_id = cmd["id"]
        self._spin = {
            "rate": math.radians(rate_dps), "sign": 1.0 if direction == "ccw" else -1.0,
            "direction": direction, "turns": turns, "timeout_s": float(timeout),
            "sub": "wait", "t0": None, "t_last": None, "next_send": 0.0, "arm_tries": 0,
            "yaw_cmd": None, "yaw_last": None, "progress_rad": 0.0, "turns_done": 0,
            "xy0": None, "drift_m": 0.0, "go_t": None,
        }
        self._emit({
            "type": "accepted", "id": cmd["id"], "command": "spin",
            "yaw_rate_dps": rate_dps, "turns": turns, "direction": direction,
        })

    def _spin_setpoint(self, yaw_enu: float):
        """Offboard velocity setpoint: no speed, bearing yaw_enu.

        The rover controller steers to atan2 of the velocity and drives its
        norm; a norm under the speed threshold is zero speed, so the boat
        turns to the bearing where it floats. PX4 is NED: north is ENU +Y.
        """
        off = OffboardControlMode()
        off.timestamp = 0
        off.velocity = True
        self.boat_offboard.publish(off)
        sp = TrajectorySetpoint()
        sp.timestamp = 0
        nan = float("nan")
        sp.position = [nan, nan, nan]
        sp.velocity = [1e-3 * math.sin(yaw_enu), 1e-3 * math.cos(yaw_enu), 0.0]
        sp.acceleration = [nan, nan, nan]
        sp.jerk = [nan, nan, nan]
        sp.yaw = nan
        sp.yawspeed = nan
        self.boat_traj.publish(sp)

    def _boat_offboard(self):
        return bool(self.boat_status and
                    self.boat_status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD)

    def _stop_spin(self, disarm: bool):
        """Leave offboard (loiter) and optionally disarm. Does not clear the lane."""
        if self._spin is None:
            return
        if disarm:
            self._boat_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                               param1=0.0, param2=FORCE_ARM)
        else:
            # AUTO_LOITER, as a finished goto leaves the boat.
            self._boat_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                               param1=1.0, param2=4.0, param3=3.0)
        self._spin = None

    def _finish_spin(self, held: bool = False, failed=None):
        s = self._spin
        if s is None:
            return
        cid = self._boat_id or self.active_id
        t = 0.0 if s["t0"] is None or s["t_last"] is None else s["t_last"] - s["t0"]
        spun_s = None if s["go_t"] is None or s["t_last"] is None else s["t_last"] - s["go_t"]
        ev = {
            "type": "spin_done", "id": cid, "failed": failed, "held": bool(held),
            "turns": s["progress_rad"] / (2.0 * math.pi), "turns_cmd": s["turns"],
            "direction": s["direction"], "yaw_rate_cmd_dps": math.degrees(s["rate"]),
            "mean_yaw_rate_dps": (
                None if not spun_s or spun_s < 1.0
                else math.degrees(s["progress_rad"]) / spun_s
            ),
            "drift_m": s["drift_m"], "elapsed_s": t,
        }
        # A hold or a failure disarms; a finished spin stays armed in loiter.
        self._stop_spin(disarm=held or failed is not None)
        self._clear_job()
        self._emit(ev)
        if failed is not None:
            self._emit({"type": "failed", "id": cid, "reason": failed})

    def _tick_spin(self):
        s = self._spin
        if s is None:
            return
        if self.boat_status_sub is None:
            self._find_boat_status_topic()
        fresh, sim_t, (boat, _) = self.gz.read(self.boat_model, self.auv_model)
        if not (fresh and boat is not None and self.boat_status):
            if s["yaw_cmd"] is not None:
                self._spin_setpoint(s["yaw_cmd"])      # keep the offboard stream alive
            return
        (bx, by, _bz), bq = boat
        yaw = rpy_from_q(bq)[2]
        if s["sub"] == "wait":
            s.update(t0=sim_t, t_last=sim_t, yaw_cmd=yaw, yaw_last=yaw, xy0=(bx, by), sub="arm")
            self.get_logger().info(
                f"spin {s['direction']} at {math.degrees(s['rate']):.1f} deg/s for {s['turns']:g} turns"
            )
        t = sim_t - s["t0"]
        dt = max(0.0, min(0.5, sim_t - s["t_last"]))
        s["t_last"] = sim_t

        if s["sub"] == "arm":
            # Setpoints must already be streaming when offboard is requested.
            self._spin_setpoint(s["yaw_cmd"])
            if self._boat_armed() and self._boat_offboard():
                s["sub"] = "go"
                s["go_t"] = sim_t
                s["yaw_cmd"] = yaw
                s["yaw_last"] = yaw
            elif t >= s["next_send"] and t >= 1.0:
                s["next_send"] = t + 1.5
                s["arm_tries"] += 1
                if s["arm_tries"] > 10:
                    why = "boat would not arm for spin" if not self._boat_armed() \
                        else "boat would not enter offboard for spin"
                    self._finish_spin(failed=why)
                    return
                if not self._boat_offboard():
                    self._boat_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                                       param1=1.0, param2=6.0)
                if not self._boat_armed():
                    self._boat_command(
                        VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                        param1=1.0, param2=FORCE_ARM if s["arm_tries"] > 2 else 0.0,
                    )
            return

        if not self._boat_armed():
            self._finish_spin(failed="boat disarmed during spin")
            return
        if not self._boat_offboard():
            self._finish_spin(failed="boat left offboard during spin")
            return
        # Advance the bearing at the commanded rate, never far ahead of the hull.
        cmd = s["yaw_cmd"] + s["sign"] * s["rate"] * dt
        lead = (cmd - yaw + math.pi) % (2.0 * math.pi) - math.pi
        lead = max(-SPIN_LEAD_MAX, min(SPIN_LEAD_MAX, lead))
        s["yaw_cmd"] = yaw + lead
        self._spin_setpoint(s["yaw_cmd"])

        dyaw = (yaw - s["yaw_last"] + math.pi) % (2.0 * math.pi) - math.pi
        s["yaw_last"] = yaw
        s["progress_rad"] += s["sign"] * dyaw
        s["drift_m"] = max(s["drift_m"], math.hypot(bx - s["xy0"][0], by - s["xy0"][1]))
        turns_done = int(max(0.0, s["progress_rad"]) // (2.0 * math.pi))
        while s["turns_done"] < turns_done:
            s["turns_done"] += 1
            self._emit({
                "type": "spin_turn", "id": self._boat_id or self.active_id,
                "turn": s["turns_done"], "turns": s["turns"],
                "elapsed_s": t, "drift_m": s["drift_m"],
            })
        if s["progress_rad"] >= s["turns"] * 2.0 * math.pi:
            self._finish_spin()
            return
        if t > s["timeout_s"]:
            self._finish_spin(failed=f"spin timeout after {s['progress_rad'] / (2.0 * math.pi):.2f} turns")

    # ---- survey (lawnmower of world gotos) ------------------------------
    def _start_survey(self, cmd):
        try:
            width = float(cmd.get("width_m"))
            length = float(cmd.get("length_m"))
        except (TypeError, ValueError):
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "survey needs width_m and length_m"})
            return
        swath = float(_param("survey", "swath_m", cmd) or max(4.0, min(width, length) / 4.0))
        heading = float(_param("survey", "heading_deg", cmd) or 0.0)
        until = cmd.get("until")
        if until not in (None, "", "tag_detected"):
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "survey.until must be null or tag_detected"})
            return
        rel = str(cmd.get("relative_to") or REL_CURRENT).lower()
        if rel in ("absolute",):
            rel = WORLD_ENU
        if rel not in (REL_CURRENT, WORLD_ENU):
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "survey.relative_to must be current|world"})
            return
        fresh, _, (boat, _) = self.gz.read(self.boat_model, self.auv_model)
        if not (fresh and boat is not None):
            self._emit({"type": "rejected", "id": cmd["id"], "reason": "no boat pose yet"})
            return
        (bx, by, _), _ = boat
        ce = cmd.get("center_east_m", cmd.get("de", cmd.get("east_m")))
        cn = cmd.get("center_north_m", cmd.get("dn", cmd.get("north_m")))
        if ce is None and cn is None:
            ce, cn = bx, by
        else:
            ce = float(ce or 0.0)
            cn = float(cn or 0.0)
            if rel == REL_CURRENT:
                ce, cn = bx + ce, by + cn
        try:
            pts = lawnmower(cn, ce, width, length, swath, heading, start=(by, bx))
        except ValueError as ex:
            self._emit({"type": "rejected", "id": cmd["id"], "reason": str(ex)})
            return
        # pts are (north, east); coral goto wants east_m/north_m world.
        wps = [(e, n) for n, e in pts]
        arrive = float(_param("survey", "arrive_m", cmd))
        timeout = float(_param("survey", "timeout_s", cmd))
        self.busy = True
        self.phase = "survey"
        self.active_id = cmd["id"]
        self._boat_id = cmd["id"]
        self._survey = {
            "wps": wps, "i": 0, "until": until or None,
            "arrive_m": arrive, "timeout_s": timeout,
            "width_m": width, "length_m": length, "swath_m": swath,
            "center": {"east_m": ce, "north_m": cn},
            "tag_detected": False, "detection": None,
        }
        self._emit({
            "type": "accepted", "id": cmd["id"], "command": "survey",
            "width_m": width, "length_m": length, "swath_m": swath,
            "waypoints": len(wps), "until": until,
            "center": self._survey["center"],
        })
        self._survey_begin_leg()

    def _survey_begin_leg(self):
        s = self._survey
        if s is None or s["i"] >= len(s["wps"]):
            self._finish_survey(tag_detected=False)
            return
        east, north = s["wps"][s["i"]]
        self.phase = "survey"
        self._goto = {
            "east": east, "north": north, "rel": WORLD_ENU,
            "arrive_m": s["arrive_m"], "timeout_s": s["timeout_s"],
            "sub": "wait", "t0": None, "target_xy": None, "target_ll": None,
            "next_send": 0.0, "arm_tries": 0, "forced_arm": False, "closest": float("inf"),
        }

    def _survey_advance_leg(self, bx, by, d, t):
        s = self._survey
        if s is None:
            return
        s["i"] += 1
        self.get_logger().info(
            f"survey leg {s['i']}/{len(s['wps'])} done at ({bx:.1f},{by:.1f}) d={d:.1f}"
        )
        if s["i"] >= len(s["wps"]):
            self._finish_survey(tag_detected=False)
            return
        # Keep armed; queue next world waypoint.
        self._survey_begin_leg()

    def _finish_survey(self, tag_detected: bool, detection=None):
        s = self._survey or {}
        cid = self.active_id
        # Soft-stop the boat if we cut a leg short for a tag.
        if tag_detected and self._boat_armed():
            self._boat_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                               param1=0.0, param2=FORCE_ARM)
        ev = {
            "type": "survey_done", "id": cid,
            "tag_detected": bool(tag_detected),
            "detection": detection or s.get("detection"),
            "legs_done": int(s.get("i") or 0),
            "legs_total": len(s.get("wps") or []),
            "width_m": s.get("width_m"), "length_m": s.get("length_m"),
            "swath_m": s.get("swath_m"),
        }
        self._clear_job()
        self._emit(ev)

    # ---- helix / coverage (AUV subprocess) ------------------------------
    def _start_helix(self, cmd):
        if self.latch.state == "attached":
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "helix rejected: xudrone is latched; detach first"})
            return
        duration = float(_param("helix", "duration_s", cmd))
        radius = float(_param("helix", "radius_m", cmd))
        omega = float(_param("helix", "omega", cmd))
        vx = float(_param("helix", "vx", cmd))
        z0 = float(_param("helix", "z0", cmd))
        runner = os.environ.get(
            "UDRONE_HELIX_RUNNER",
            "/root/udrone_boat/behaviours/run_helix.py",
        )
        if not os.path.isfile(runner):
            here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "run_helix.py")
            runner = here if os.path.isfile(here) else "/root/udrone_boat/src/udrone_sinusoidal_controller.py"

        env = {
            **os.environ,
            "GZ_PARTITION": os.environ.get("GZ_PARTITION", "aquatic"),
            "ROS_DOMAIN_ID": os.environ.get("ROS_DOMAIN_ID", "84"),
            "UDRONE_HELIX_DUR": str(duration),
            "UDRONE_HELIX_R": str(radius),
            "UDRONE_HELIX_OMEGA": str(omega),
            "UDRONE_HELIX_VX": str(vx),
            "UDRONE_HELIX_Z0": str(z0),
            "UDRONE_GZ_MODEL": self.auv_model,
            "UDRONE_PX4_INSTANCE": str(self.auv_px4),
            "UDRONE_HELIX_BEHAVIOUR": "1",
        }
        meta = {
            "duration_s": duration, "radius_m": radius, "omega": omega, "vx": vx, "z0": z0,
        }
        self._spawn_auv("helix", cmd["id"], runner, env, meta, "/tmp/coral_helix.log", cmd=cmd)

    def _start_shape(self, cmd):
        if self.latch.state == "attached":
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "shape rejected: xudrone is latched; detach first"})
            return
        shape = str(_param("shape", "shape", cmd))
        try:
            size = float(cmd.get("size_m", cmd.get("radius_m")) or _default("shape", "size_m"))
            loops = float(cmd.get("loops") or _default("shape", "loops"))
            z0 = float(cmd.get("z0") or _default("shape", "z0"))
            raw_speed = cmd.get("speed_mps")
            speed = None if raw_speed in (None, "") else float(raw_speed)
        except (TypeError, ValueError):
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "shape size, loops, and speed must be numbers"})
            return
        if speed is None and cmd.get("power_pct") not in (None, ""):
            speed = max(0.05, cruise_speed() * mp.normalize_power(cmd["power_pct"]))
        if speed is not None:
            speed = max(0.05, speed)
        runner = os.environ.get(
            "UDRONE_SHAPE_RUNNER",
            "/root/udrone_boat/behaviours/run_shape.py",
        )
        env = {
            **os.environ,
            "GZ_PARTITION": os.environ.get("GZ_PARTITION", "aquatic"),
            "ROS_DOMAIN_ID": os.environ.get("ROS_DOMAIN_ID", "84"),
            "UDRONE_SHAPE": shape,
            "UDRONE_SHAPE_SIZE": str(size),
            "UDRONE_SHAPE_LOOPS": str(loops),
            "UDRONE_SHAPE_Z": str(z0),
            "UDRONE_GZ_MODEL": self.auv_model,
            "UDRONE_PX4_INSTANCE": str(self.auv_px4),
            "UDRONE_HELIX_BEHAVIOUR": "1",
        }
        if speed is not None:
            env["UDRONE_SHAPE_SPEED"] = str(speed)
        meta = {"shape": shape, "size_m": size, "loops": loops, "z0": z0}
        if speed is not None:
            meta["speed_mps"] = speed
        self._spawn_auv("shape", cmd["id"], runner, env, meta, "/tmp/coral_shape.log", cmd=cmd)

    def _start_swim(self, cmd):
        if self.latch.state == "attached":
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "swim rejected: xudrone is latched; detach first"})
            return
        rel = str(cmd.get("relative_to", "current")).lower()
        if rel == "absolute":
            rel = "world"
        if rel not in ("current", "world", "heading"):
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "swim.relative_to must be current|world|heading"})
            return
        try:
            north = float(cmd.get("north_m", 0.0) or 0.0)
            east = float(cmd.get("east_m", 0.0) or 0.0)
            along = cmd.get("along_heading_m")
            along_f = None if along is None else float(along)
            raw_speed = _param("swim", "speed_mps", cmd)
            if raw_speed in (None, ""):
                pace = mp.normalize_power(cmd["power_pct"]) if cmd.get("power_pct") not in (None, "") else 1.0
                speed = cruise_speed() * pace
            else:
                speed = float(raw_speed)
            arrive = float(_param("swim", "arrive_m", cmd))
        except (TypeError, ValueError):
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "swim offsets and speed must be numbers"})
            return
        if rel == "heading":
            fwd = along_f if along_f is not None else north
            leg = math.hypot(fwd, east)
        elif rel == "world":
            leg = None
        else:
            leg = math.hypot(east, north)
        if leg is not None and leg < 0.5:
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "swim leg is shorter than 0.5 m"})
            return
        if leg is not None and leg > 60.0:
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "swim leg is longer than 60 m"})
            return
        if speed <= 0.0:
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "swim.speed_mps must be positive"})
            return
        depth = cmd.get("depth_m", cmd.get("z0"))
        if depth not in (None, ""):
            try:
                depth = float(depth)
            except (TypeError, ValueError):
                self._emit({"type": "rejected", "id": cmd["id"],
                            "reason": "swim depth_m must be a number"})
                return
            # depth_m is metres below the surface, matching the status line.
            # The tracker holds Gazebo z, which is up.
            if depth > 0.0:
                depth = -depth
        runner = os.environ.get(
            "UDRONE_SWIM_RUNNER",
            "/root/udrone_boat/behaviours/run_swim.py",
        )
        if not os.path.isfile(runner):
            here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "run_swim.py")
            if not os.path.isfile(here):
                self._emit({"type": "rejected", "id": cmd["id"],
                            "reason": f"swim runner not found ({runner})"})
                return
            runner = here
        env = {
            **os.environ,
            "GZ_PARTITION": os.environ.get("GZ_PARTITION", "aquatic"),
            "ROS_DOMAIN_ID": os.environ.get("ROS_DOMAIN_ID", "84"),
            "UDRONE_SWIM_NORTH": str(north),
            "UDRONE_SWIM_EAST": str(east),
            "UDRONE_SWIM_REL": rel,
            "UDRONE_SWIM_SPEED": str(speed),
            "UDRONE_SWIM_ARRIVE": str(arrive),
            "UDRONE_GZ_MODEL": self.auv_model,
            "UDRONE_PX4_INSTANCE": str(self.auv_px4),
            "UDRONE_HELIX_BEHAVIOUR": "1",
        }
        if along_f is not None:
            env["UDRONE_SWIM_ALONG"] = str(along_f)
        if depth is not None and depth != "":
            env["UDRONE_SWIM_DEPTH"] = str(float(depth))
        meta = {
            "north_m": north, "east_m": east, "relative_to": rel,
            "speed_mps": speed, "arrive_m": arrive,
        }
        if along_f is not None:
            meta["along_heading_m"] = along_f
        if depth is not None and depth != "":
            meta["depth_m"] = float(depth)
        self._spawn_auv("swim", cmd["id"], runner, env, meta, "/tmp/coral_swim.log", cmd=cmd)

    def _start_hoop(self, cmd):
        if self.latch.state == "attached":
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "hoop rejected: xudrone is latched; detach first"})
            return
        runner = os.environ.get(
            "UDRONE_HOOP_RUNNER",
            "/root/udrone_boat/behaviours/run_hoop.py",
        )
        if not os.path.isfile(runner):
            here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "run_hoop.py")
            if not os.path.isfile(here):
                self._emit({"type": "rejected", "id": cmd["id"],
                            "reason": f"hoop runner not found ({runner})"})
                return
            runner = here
        env = {
            **os.environ,
            "GZ_PARTITION": os.environ.get("GZ_PARTITION", "aquatic"),
            "ROS_DOMAIN_ID": os.environ.get("ROS_DOMAIN_ID", "84"),
            "UDRONE_GZ_MODEL": self.auv_model,
            "UDRONE_PX4_INSTANCE": str(self.auv_px4),
            "UDRONE_HELIX_BEHAVIOUR": "1",
        }
        try:
            import theta as _theta
            for ek, ev in _theta.to_env(_theta.load()).items():
                if ek.startswith("UDRONE_HOOP_"):
                    env.setdefault(ek, ev)
        except Exception as ex:
            self.get_logger().error(f"theta not applied, runner defaults in use: {ex}")
        forward = [
            (name, p["env"])
            for name, p in (skill_registry.skill_spec("hoop").get("params") or {}).items()
            if p.get("env")
        ] + [("speed_mps", "UDRONE_HOOP_SPEED"), ("standoff_m", "UDRONE_HOOP_STANDOFF")]
        for key, env_key in forward:
            if cmd.get(key) not in (None, ""):
                env[env_key] = str(float(cmd[key]))
        # A plan that continues after the hoop (e.g. a rendezvous) keeps the
        # vehicle armed on a missed pass instead of disarming it.
        if str(cmd.get("on_fail") or "").lower() == "hold":
            env["UDRONE_HOOP_FAIL_HOLD"] = "1"
        self._spawn_auv("hoop", cmd["id"], runner, env, {}, "/tmp/coral_hoop.log", cmd=cmd)

    def _start_track(self, cmd):
        if self.latch.state == "attached":
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "track rejected: xudrone is latched; detach first"})
            return
        runner = os.environ.get(
            "UDRONE_TRACK_RUNNER",
            "/root/udrone_boat/behaviours/run_track_otter.py",
        )
        if not os.path.isfile(runner):
            here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "run_track_otter.py")
            if not os.path.isfile(here):
                self._emit({"type": "rejected", "id": cmd["id"],
                            "reason": f"track runner not found ({runner})"})
                return
            runner = here
        env = {
            **os.environ,
            "GZ_PARTITION": os.environ.get("GZ_PARTITION", "aquatic"),
            "ROS_DOMAIN_ID": os.environ.get("ROS_DOMAIN_ID", "84"),
            "UDRONE_GZ_MODEL": self.auv_model,
            "UDRONE_PX4_INSTANCE": str(self.auv_px4),
            "UDRONE_HELIX_BEHAVIOUR": "1",
        }
        if cmd.get("duration_s") not in (None, ""):
            env["UDRONE_TRACK_DURATION"] = str(float(cmd["duration_s"]))
        if cmd.get("standoff_m") not in (None, ""):
            env["UDRONE_TRACK_STANDOFF"] = str(float(cmd["standoff_m"]))
        self._spawn_auv("track", cmd["id"], runner, env, {}, "/tmp/coral_track.log", cmd=cmd)

    def _start_search_otter(self, cmd):
        if self.latch.state == "attached":
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "search_otter rejected: xudrone is latched; detach first"})
            return
        runner = os.environ.get(
            "UDRONE_SEARCH_OTTER_RUNNER",
            "/root/udrone_boat/behaviours/run_search_otter.py",
        )
        if not os.path.isfile(runner):
            here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "run_search_otter.py")
            if not os.path.isfile(here):
                self._emit({"type": "rejected", "id": cmd["id"],
                            "reason": f"search_otter runner not found ({runner})"})
                return
            runner = here
        env = {
            **os.environ,
            "GZ_PARTITION": os.environ.get("GZ_PARTITION", "aquatic"),
            "ROS_DOMAIN_ID": os.environ.get("ROS_DOMAIN_ID", "84"),
            "UDRONE_GZ_MODEL": self.auv_model,
            "UDRONE_PX4_INSTANCE": str(self.auv_px4),
            "UDRONE_HELIX_BEHAVIOUR": "1",
        }
        self._spawn_auv(
            "search_otter", cmd["id"], runner, env, {},
            "/tmp/coral_search_otter.log", cmd=cmd,
        )

    def _start_rendezvous(self, cmd):
        runner = os.environ.get(
            "UDRONE_RENDEZVOUS_RUNNER",
            "/root/udrone_boat/behaviours/run_rendezvous.py",
        )
        if not os.path.isfile(runner):
            here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "run_rendezvous.py")
            if not os.path.isfile(here):
                self._emit({"type": "rejected", "id": cmd["id"],
                            "reason": f"rendezvous runner not found ({runner})"})
                return
            runner = here
        env = {
            **os.environ,
            "GZ_PARTITION": os.environ.get("GZ_PARTITION", "aquatic"),
            "ROS_DOMAIN_ID": os.environ.get("ROS_DOMAIN_ID", "84"),
            "UDRONE_GZ_MODEL": self.auv_model,
            "UDRONE_PX4_INSTANCE": str(self.auv_px4),
            "UDRONE_HELIX_BEHAVIOUR": "1",
        }
        # CEM / RL / θ-file knobs → run_rendezvous env (see UDRONE_RDV_*).
        try:
            import theta as _theta
            for ek, ev in _theta.to_env(_theta.load()).items():
                env.setdefault(ek, ev)
        except Exception as ex:
            self.get_logger().error(f"theta not applied, runner defaults in use: {ex}")
        for key, env_key in (
            ("chase_mps", "UDRONE_RDV_CHASE"),
            ("climb_mps", "UDRONE_RDV_CLIMB"),
            ("close_rate", "UDRONE_RDV_CLOSE_RATE"),
            ("blend", "UDRONE_RDV_BLEND"),
            ("glide_mps", "UDRONE_RDV_GLIDE"),
            ("flare_mps", "UDRONE_RDV_FLARE"),
            ("capture_mps", "UDRONE_RDV_CAPTURE"),
            ("aft_m", "UDRONE_RDV_AFT"),
            ("kappa", "UDRONE_RDV_KAPPA"),
        ):
            if cmd.get(key) not in (None, ""):
                env[env_key] = str(float(cmd[key]))
        self._spawn_auv("rendezvous", cmd["id"], runner, env, {}, "/tmp/coral_rendezvous.log", cmd=cmd)

    def _start_spin_dock(self, cmd):
        runner = os.environ.get(
            "UDRONE_SPINDOCK_RUNNER",
            "/root/udrone_boat/behaviours/run_spin_dock.py",
        )
        if not os.path.isfile(runner):
            here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "run_spin_dock.py")
            if not os.path.isfile(here):
                self._emit({"type": "rejected", "id": cmd["id"],
                            "reason": f"spin_dock runner not found ({runner})"})
                return
            runner = here
        env = {
            **os.environ,
            "GZ_PARTITION": os.environ.get("GZ_PARTITION", "aquatic"),
            "ROS_DOMAIN_ID": os.environ.get("ROS_DOMAIN_ID", "84"),
            "UDRONE_GZ_MODEL": self.auv_model,
            "UDRONE_PX4_INSTANCE": str(self.auv_px4),
            "UDRONE_HELIX_BEHAVIOUR": "1",
            "UDRONE_SPINDOCK_VERDICT": SPIN_VERDICT,
        }
        meta = {}
        try:
            for name, spec in (skill_registry.skill_spec("spin_dock").get("params") or {}).items():
                value = _param("spin_dock", name, cmd)
                if value in (None, "") or not spec.get("env"):
                    continue
                if name == "direction":
                    value = str(value).lower()
                    if value not in ("ccw", "cw"):
                        raise ValueError("direction must be ccw|cw")
                else:
                    value = float(value)
                    if name == "max_passes":
                        value = int(value)
                env[spec["env"]] = str(value)
                meta[name] = value
        except (TypeError, ValueError) as ex:
            self._emit({"type": "rejected", "id": cmd["id"], "reason": f"spin_dock args: {ex}"})
            return
        # The boat's own spin direction, when it is already running here.
        if self._spin is not None and cmd.get("direction") in (None, ""):
            env["UDRONE_SPINDOCK_DIRECTION"] = meta["direction"] = self._spin["direction"]
        try:
            os.remove(SPIN_VERDICT)
        except OSError:
            pass
        self._spawn_auv("spin_dock", cmd["id"], runner, env, meta, "/tmp/coral_spin_dock.log", cmd=cmd)

    def _start_coverage(self, cmd):
        if self.latch.state == "attached":
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "coverage rejected: xudrone is latched; detach first"})
            return
        width = float(_param("coverage", "width_m", cmd))
        length = cmd.get("length_m")
        if length in (None, ""):
            length = cmd.get("width_m")
        if length in (None, ""):
            length = _param("coverage", "length_m")
        length = float(width if length in (None, "") else length)
        swath = float(_param("coverage", "swath_m", cmd))
        layers = int(float(_param("coverage", "layers", cmd)))
        z_top = float(_param("coverage", "z_top", cmd))
        z_bottom = float(_param("coverage", "z_bottom", cmd))
        if cmd.get("speed_mps") not in (None, ""):
            speed = float(cmd["speed_mps"])
        elif cmd.get("power_pct") not in (None, ""):
            speed = float(_default("coverage", "speed_mps")) * mp.normalize_power(cmd["power_pct"])
        else:
            speed = float(_param("coverage", "speed_mps"))
        heading = float(_param("coverage", "heading_deg", cmd))
        until = cmd.get("until")
        if until not in (None, "", "tag_detected"):
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "coverage.until must be null or tag_detected"})
            return
        if width <= 0 or length <= 0 or swath <= 0 or layers < 1:
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "coverage needs positive width/length/swath and layers>=1"})
            return
        runner = os.environ.get(
            "UDRONE_COV_RUNNER",
            "/root/udrone_boat/behaviours/run_coverage.py",
        )
        if not os.path.isfile(runner):
            here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "run_coverage.py")
            if not os.path.isfile(here):
                self._emit({"type": "rejected", "id": cmd["id"],
                            "reason": f"coverage runner not found ({runner})"})
                return
            runner = here

        env = {
            **os.environ,
            "GZ_PARTITION": os.environ.get("GZ_PARTITION", "aquatic"),
            "ROS_DOMAIN_ID": os.environ.get("ROS_DOMAIN_ID", "84"),
            "UDRONE_COV_WIDTH": str(width),
            "UDRONE_COV_LENGTH": str(length),
            "UDRONE_COV_SWATH": str(swath),
            "UDRONE_COV_LAYERS": str(layers),
            "UDRONE_COV_Z_TOP": str(z_top),
            "UDRONE_COV_Z_BOTTOM": str(z_bottom),
            "UDRONE_COV_SPEED": str(speed),
            "UDRONE_COV_HEADING": str(heading),
            "UDRONE_GZ_MODEL": self.auv_model,
            "UDRONE_PX4_INSTANCE": str(self.auv_px4),
        }
        ce = cmd.get("center_east_m", cmd.get("de", cmd.get("east_m")))
        cn = cmd.get("center_north_m", cmd.get("dn", cmd.get("north_m")))
        if ce is not None and cn is not None:
            env["UDRONE_COV_CENTER_E"] = str(float(ce))
            env["UDRONE_COV_CENTER_N"] = str(float(cn))
        plan = cmd.get("plan")
        target = cmd.get("target", "bed")
        if plan not in (None, "", "map", "lawnmower") or target not in ("bed", "camera"):
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "coverage.plan must be map|lawnmower and target bed|camera"})
            return
        if plan == "map":
            env["UDRONE_COV_PLAN"] = "map"
            env["UDRONE_COV_TARGET"] = target
        meta = {
            "width_m": width, "length_m": length, "swath_m": swath,
            "layers": layers, "z_top": z_top, "z_bottom": z_bottom,
            "speed_mps": speed, "heading_deg": heading,
            "until": until or None,
        }
        if plan == "map":
            meta.update(plan="map", target=target)
        if ce is not None and cn is not None:
            meta["center_east_m"] = float(ce)
            meta["center_north_m"] = float(cn)
        self._spawn_auv("coverage", cmd["id"], runner, env, meta, "/tmp/coral_coverage.log", cmd=cmd)

    def _start_approach_tag(self, cmd):
        # Front-cam IBVS → VehicleRatesSetpoint (pitch/yaw rates + thrust).
        # standoff_m = desired optical range (m); ENU centre is optional/legacy.
        self._refresh_auv_target(force=True)
        tag_id = int(float(_param("approach_tag", "tag_id", cmd)))
        standoff = float(_param("approach_tag", "standoff_m", cmd))
        depth = float(_param("approach_tag", "depth_m", cmd))
        # depth_m is metres below the surface, the same words as a swim.
        # A value that is already a world-z (negative) is left alone.
        if depth > 0.0:
            depth = -depth
        arrive = float(_param("approach_tag", "arrive_m", cmd))
        depth_tol = float(_param("approach_tag", "depth_tol_m", cmd))
        if cmd.get("speed_mps") not in (None, ""):
            speed = float(cmd["speed_mps"])
        elif cmd.get("power_pct") not in (None, ""):
            speed = float(_default("approach_tag", "speed_mps")) * mp.normalize_power(cmd["power_pct"])
        else:
            speed = float(_param("approach_tag", "speed_mps"))
        settle = float(_param("approach_tag", "settle_s", cmd))
        timeout = float(_param("approach_tag", "timeout_s", cmd))
        acquire = float(_param("approach_tag", "acquire_s", cmd))
        search_budget = _param("approach_tag", "search_budget_s", cmd)
        search_budget = float(max(acquire, 45.0) if search_budget is None else search_budget)
        search_r0 = float(_param("approach_tag", "search_r0_m", cmd))
        search_r_max = float(_param("approach_tag", "search_r_max_m", cmd))
        tag_size = float(_param("approach_tag", "tag_size_m", cmd))
        if timeout <= 0:
            self._emit({"type": "rejected", "id": cmd["id"],
                        "reason": "approach_tag needs positive timeout_s"})
            return
        if standoff <= 0:
            standoff = 1.5
        runner = os.environ.get(
            "UDRONE_APPROACH_RUNNER",
            "/root/udrone_boat/behaviours/run_approach_tag.py",
        )
        if not os.path.isfile(runner):
            here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "run_approach_tag.py")
            if not os.path.isfile(here):
                self._emit({"type": "rejected", "id": cmd["id"],
                            "reason": f"approach_tag runner not found ({runner})"})
                return
            runner = here

        ce = cmd.get("center_east_m", cmd.get("de", cmd.get("east_m")))
        cn = cmd.get("center_north_m", cmd.get("dn", cmd.get("north_m")))
        # Optional ENU seed for attitude-rate search before the front cam locks.
        if (ce is None or cn is None) and isinstance(self.last_detection, dict):
            det = self.last_detection
            if det.get("e") is not None and det.get("n") is not None:
                ce = det.get("e") if ce is None else ce
                cn = det.get("n") if cn is None else cn
        if ce is None and cn is None:
            ce = _default("approach_tag", "center_east_m")
            cn = _default("approach_tag", "center_north_m")

        env = {
            **os.environ,
            "GZ_PARTITION": os.environ.get("GZ_PARTITION", "aquatic"),
            "ROS_DOMAIN_ID": os.environ.get("ROS_DOMAIN_ID", "84"),
            "UDRONE_APPROACH_TAG_ID": str(tag_id),
            "UDRONE_APPROACH_STANDOFF": str(standoff),
            "UDRONE_APPROACH_DEPTH": str(depth),
            "UDRONE_APPROACH_ARRIVE": str(arrive),
            "UDRONE_APPROACH_DEPTH_TOL": str(depth_tol),
            "UDRONE_APPROACH_SPEED": str(speed),
            "UDRONE_APPROACH_SETTLE": str(settle),
            "UDRONE_APPROACH_TIMEOUT": str(timeout),
            "UDRONE_APPROACH_ACQUIRE": str(acquire),
            "UDRONE_APPROACH_SEARCH_BUDGET": str(search_budget),
            "UDRONE_APPROACH_SEARCH_R0": str(search_r0),
            "UDRONE_APPROACH_SEARCH_RMAX": str(search_r_max),
            "UDRONE_APPROACH_TAG_SIZE": str(tag_size),
            "UDRONE_APPROACH_DET_TOPIC": str(_param("approach_tag", "det_topic")),
            "UDRONE_APPROACH_INFO_TOPIC": str(_param("approach_tag", "info_topic")),
        }
        try:
            import theta as _theta
            for ek, ev in _theta.to_env(_theta.load()).items():
                if ek.startswith("UDRONE_APPROACH_"):
                    env.setdefault(ek, ev)
        except Exception as ex:
            self.get_logger().error(f"theta not applied, runner defaults in use: {ex}")
        for key, env_key in (
            ("tag_thrust", "UDRONE_APPROACH_THRUST"),
            ("turn_rate_rad_s", "UDRONE_APPROACH_YAW_RATE"),
        ):
            if cmd.get(key) not in (None, ""):
                env[env_key] = str(float(cmd[key]))
        env["UDRONE_GZ_MODEL"] = self.auv_model
        env["UDRONE_PX4_INSTANCE"] = str(self.auv_px4)
        if ce is not None and cn is not None:
            env["UDRONE_APPROACH_CENTER_E"] = str(float(ce))
            env["UDRONE_APPROACH_CENTER_N"] = str(float(cn))
        meta = {
            "tag_id": tag_id, "standoff_m": standoff, "depth_m": depth,
            "arrive_m": arrive, "depth_tol_m": depth_tol, "speed_mps": speed,
            "settle_s": settle, "timeout_s": timeout, "tag_size_m": tag_size,
            "search_budget_s": search_budget, "search_r0_m": search_r0,
            "search_r_max_m": search_r_max, "mode": "ibvs_rates_search",
        }
        if ce is not None and cn is not None:
            meta["center_east_m"] = float(ce)
            meta["center_north_m"] = float(cn)
        self._spawn_auv("approach", cmd["id"], runner, env, meta, "/tmp/coral_approach.log", cmd=cmd)

    def _finish_coverage(self, tag_detected: bool, detection=None):
        meta = dict(self._helix_meta or {})
        cid = self.active_id
        self._kill_auv_proc()
        ev = {
            "type": "coverage_done", "id": cid,
            "failed": None,
            "tag_detected": bool(tag_detected),
            "detection": detection or self.last_detection,
            **{k: v for k, v in meta.items() if k != "until"},
            "until": meta.get("until"),
        }
        self._clear_job()
        self._emit(ev)

    def _with_power(self, cmd: dict, env: dict, meta: dict | None = None) -> dict:
        """Stamp UDRONE_POWER_PCT so runners share one energy / smoothness knob."""
        raw = cmd.get("power_pct", cmd.get("power"))
        if raw in (None, ""):
            return env
        pct = mp.power_pct(raw)
        env = {**env, "UDRONE_POWER_PCT": str(pct)}
        if meta is not None:
            meta["power_pct"] = pct
        return env

    def _spawn_auv(self, kind: str, cid: str, runner: str, env: dict, meta: dict,
                   log_path: str, cmd: dict | None = None):
        if cmd is not None:
            env = self._with_power(cmd, env, meta)
        self.busy = True
        self.phase = kind
        self.active_id = cid
        self._auv_kind = kind
        self._auv_id = cid
        self._auv_phase = kind
        self._helix_meta = meta
        # Truncate so each swim has a clean log (avoid orphan append noise).
        log = open(log_path, "wb", buffering=0)
        self._helix_proc = subprocess.Popen(
            [sys.executable, "-u", runner],
            env=env, stdout=log, stderr=subprocess.STDOUT,
        )
        self._emit({
            "type": "accepted", "id": cid, "command": kind,
            **meta, "pid": self._helix_proc.pid,
        })

    def _tick_auv(self):
        if self._helix_proc is None:
            return
        rc = self._helix_proc.poll()
        if rc is None:
            return
        kind = self._auv_kind or self.phase or "helix"
        done = f"{kind}_done"
        meta = self._helix_meta or {}
        if kind == "approach":
            ev = {
                "type": "approach_done", "id": self.active_id,
                "arrived": rc == 0, "failed": None if rc == 0 else f"approach exited {rc}",
                "detection": self.last_detection, **meta,
            }
            self._clear_job()
            self._emit(ev)
            if rc != 0:
                self._emit({"type": "failed", "id": ev["id"],
                            "reason": ev["failed"]})
            return
        if kind == "hoop":
            verdict = self._load_hoop_verdict()
            if verdict:
                meta = {
                    **meta,
                    "hoop_pass": bool(verdict.get("pass")),
                    "why": verdict.get("why"),
                    "exit_miss_m": verdict.get("exit_miss_m"),
                    "plane": verdict.get("plane"),
                    "reacquire_n": verdict.get("reacquire_n"),
                    "exit_s": verdict.get("exit_s"),
                    "exit_y": verdict.get("exit_y"),
                    "exit_z": verdict.get("exit_z"),
                    "held": bool(verdict.get("held")),
                }
                if rc == 0 and not verdict.get("pass"):
                    rc = 1
        if kind == "spin_dock":
            verdict = self._load_json(SPIN_VERDICT)
            if verdict:
                meta = {**meta, **{k: verdict.get(k) for k in (
                    "why", "turns_matched", "passes_missed", "pass_miss_m", "goarounds",
                    "attach_tries", "matched_s", "close_s", "attach_s", "attach",
                )}}
        if rc == 0:
            self._emit({"type": done, "id": self.active_id, "failed": None,
                        "tag_detected": False, **meta})
        else:
            reason = (
                str(meta.get("why") or f"{kind} exited {rc}")
                if kind in ("hoop", "spin_dock") else f"{kind} exited {rc}"
            )
            self._emit({"type": done, "id": self.active_id,
                        "failed": reason, "tag_detected": False, **meta})
            self._emit({"type": "failed", "id": self.active_id, "reason": reason})
        self._clear_job()

    def _load_hoop_verdict(self):
        return self._load_json(os.environ.get("UDRONE_HOOP_VERDICT", "/tmp/coral_hoop_verdict.json"))

    @staticmethod
    def _load_json(path):
        try:
            with open(path, encoding="utf-8") as handle:
                data = json.load(handle)
        except (OSError, ValueError):
            return None
        return data if isinstance(data, dict) else None

    # ---- main tick ------------------------------------------------------
    def _tick(self):
        boat = self._goto is not None or self._circle is not None
        auv = self._helix_proc is not None
        if self.phase == "dock":
            self._tick_dock()
        if self._spin is not None and self.phase == "spin":
            self._tick_spin()
        elif self._spin is not None and self._boat_id:
            prev = (self.active_id, self.phase)
            self.active_id = self._boat_id
            self.phase = "spin"
            self._tick_spin()
            if self._spin is not None:
                self.active_id, self.phase = prev
        elif self._circle is not None and self.phase == "circle":
            self._tick_circle()
        elif self._circle is not None and self._boat_id:
            prev = (self.active_id, self.phase)
            self.active_id = self._boat_id
            self.phase = "circle"
            self._tick_circle()
            if self._circle is not None:
                self.active_id, self.phase = prev
        elif boat and self.phase in ("goto", "survey"):
            self._tick_goto()
        elif self._goto is not None and self._boat_id:
            prev = (self.active_id, self.phase)
            self.active_id = self._boat_id
            self.phase = "survey" if self._survey is not None else "goto"
            self._tick_goto()
            if self._goto is not None:
                self.active_id, self.phase = prev
        if auv and self.phase in _AUV_PHASES:
            self._tick_auv()
        elif auv and self._auv_id:
            prev = (self.active_id, self.phase)
            self.active_id = self._auv_id
            self.phase = self._auv_phase or self._auv_kind or "helix"
            self._tick_auv()
            if self._helix_proc is not None:
                self.active_id, self.phase = prev

    def destroy_node(self):
        if self._helix_proc is not None and self._helix_proc.poll() is None:
            self._helix_proc.terminate()
        self.gz.stop()
        self.latch.stop()
        super().destroy_node()


def main():
    rclpy.init()
    node = CoralBehaviours()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
