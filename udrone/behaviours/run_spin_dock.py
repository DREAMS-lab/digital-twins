#!/usr/bin/env python3
"""Dock xudrone under otter_k while the boat spins in place ("Interstellar docking").

The hull matches the boat's turn on a circle below it, nose locked to the
boat's heading, then slides that circle under the nest while it rises and
latches as it passes through the weld gate. A pass that does not latch comes
round again one boat turn later. Geometry and stages: spin_dock_geom.

The boat pose and yaw rate are the simulator's (Gazebo pose stream), and so
is the hull's position relative to the boat: the guide works on the Gazebo
poses of both, and its reference is handed to the controller shifted by the
estimator's offset from Gazebo, so that offset (up to 0.19 m in the first
flights) does not move the pass. No camera is used. Coral command type
``spin_dock``; the boat side is ``spin``.
If the latch is already attached the behaviour reports landed.
"""
from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import time

sys.path.insert(0, os.environ.get("UDRONE_SRC", "/root/udrone_boat/src"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import rclpy

from patterns import world_offset_to_path
from spin_dock_geom import SpinDockGuide, SpinDockParams, preview
from track_geom import BaselineVelocity
from udrone_sinusoidal_controller import UdroneHelixController, spin_until_done

DOCK_TOPIC = "/udrone_dock/command"
ATTACH_RETRY_S = 1.5
DEPTH_I_PASS_N = 0.8        # cap on the learned depth trim while under the boat
VERDICT_PATH = os.environ.get("UDRONE_SPINDOCK_VERDICT", "/tmp/coral_spin_dock_verdict.json")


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


class UdroneSpinDock(UdroneHelixController):
    def __init__(self, **kwargs):
        self.guide = SpinDockGuide(params_from_env())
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
        self.get_logger().info(
            f"spin dock: circle r={p.radius_m:g} m, match {p.below_entry_m:g} m below the nest, "
            f"pass {p.below_end_m:g} m below, slide over {p.slide_turns:g} turn, "
            f"budget={p.budget_s:g}s"
        )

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
        self._attach_cone = {
            "range_m": cone["range"], "lateral_m": cone["lateral"],
            "yaw_deg": math.degrees(cone["yaw"]), "tilt_deg": math.degrees(cone["tilt"]),
            "omega_dps": math.degrees(g.get("omega", 0.0)),
        }
        print(
            f"SPINDOCK_ATTACH try={self._attach_n} range={cone['range']:.2f} "
            f"lateral={cone['lateral']:.2f} yaw={math.degrees(cone['yaw']):+.0f}deg "
            f"tilt={math.degrees(cone['tilt']):.0f}deg "
            f"omega={math.degrees(g.get('omega', 0.0)):+.1f}deg/s",
            flush=True,
        )

    def _control(self, tm, auv, boat):
        if self.latch.state == "attached":
            if not self._landed:
                print(
                    f"SPINDOCK_LANDED after {self._attach_n} ATTACH, "
                    f"{self.guide.turns_matched():.2f} boat turns since the spin was matched",
                    flush=True,
                )
            self._landed = True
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
