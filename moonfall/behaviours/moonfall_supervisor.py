#!/usr/bin/env python3
"""moonfall mission supervisor: the LLM stack's door into the lunar-orbit twin.

Speaks the dreams_llm_ros2 mission-supervisor contract for callsign moonfall, so
dreams_mcp (instruct, propose_flight, the panel's agent) drives it like any robot:

  in   /moonfall/mission_supervisor/operator_command  std_msgs/String JSON
       {type: instruction | abort | rtl | land | hold | reset, id, source, reason,
        text, dry_run}
  out  /moonfall/mission_supervisor/status            std_msgs/String JSON, 1 Hz and on
       change: {robot, phase, mission, last_operator_command: {id, type, accepted,
       result, message, plan, steps, ...}}
       /moonfall/drone_context/summary                std_msgs/String, 1 Hz paragraph

Instructions are parsed by moonfall_skills (the registry vocabulary); a mission
runs /root/moonfall/dock.sh (twin reset + moonfall_dock.py) in its own session
and is followed through its JSONL log. Results: dry_run, needs_clarification,
rejected, in_progress, completed (docked), failed, stopped.
"""
import json
import os
import re
import signal
import subprocess
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from moonfall_common import CRAFT, Truth, qrot, qconj, yaw_of
from moonfall_skills import load_skills, parse
from gz.transport13 import Node as GzNode
from gz.msgs10.stringmsg_pb2 import StringMsg

NS = "/moonfall"
DOCK_SH = "/root/moonfall/dock.sh"
RUNS = "/root/moonfall/runs"
NEST = np.array([0.0, 0.0, -0.17])
RESET_CMD = "stop_moonfall.sh; start_moonfall.sh --gui && sleep 35"
HUD_CMD = "moonfall_hud.sh"
DOCK_PATTERN = "[m]oonfall_dock.py --spin"
MISSION_TIMEOUT_S = 800.0


class Supervisor(Node):
    def __init__(self):
        super().__init__("mission_supervisor", namespace=NS)
        self.skills = load_skills()
        self.lock = threading.RLock()
        self.phase = "idle"
        self.mission = None
        self.last = {}
        self.done = None
        self.proc = None
        self.truth = Truth([c["model"] for c in CRAFT.values()])
        self.dock_state = ""
        self.gz = GzNode()
        self.gz.subscribe(StringMsg, "/moonfall/dock/state", self._on_dock)
        self.status_pub = self.create_publisher(String, "mission_supervisor/status", 10)
        self.summary_pub = self.create_publisher(String, "drone_context/summary", 10)
        self.create_subscription(String, "mission_supervisor/operator_command", self._on_command, 10)
        self.create_timer(1.0, self._tick)
        self.get_logger().info(f"moonfall supervisor up: skills {list(self.skills)}")

    def _on_dock(self, msg):
        self.dock_state = msg.data

    # ---- commands ----
    def _on_command(self, msg):
        try:
            cmd = json.loads(msg.data)
        except ValueError:
            self.get_logger().warning(f"operator_command is not JSON: {msg.data[:80]}")
            return
        kind = str(cmd.get("type") or "")
        ack = {"id": cmd.get("id"), "type": kind, "source": cmd.get("source"), "t": time.time(),
               "accepted": None, "result": "planning"}
        self._set_last(ack)
        self.get_logger().info(f"{kind} {ack['id']} from {cmd.get('source')}: "
                               f"{str(cmd.get('text') or cmd.get('reason') or '')[:160]!r}"
                               + (" (dry run)" if cmd.get("dry_run") else ""))
        try:
            if kind == "instruction":
                self._instruction(ack, str(cmd.get("text") or cmd.get("reason") or ""), bool(cmd.get("dry_run")))
            elif kind in ("abort", "rtl", "land", "hold"):
                self._run_skill(ack, parse("abort", self.skills)[0])
            elif kind == "reset":
                self._run_skill(ack, parse("reset", self.skills)[0])
            else:
                ack.update(accepted=False, result="rejected",
                           message=f"moonfall does not take '{kind}'; send an instruction such as "
                                   "\"execute interstellar mission\", or abort / reset")
        except Exception as e:  # noqa: BLE001 - reported in the ack
            ack.update(accepted=False, result="rejected", message=f"{type(e).__name__}: {e}")
        self._set_last(ack)
        self.get_logger().info(f"{kind} {ack.get('id')}: {ack.get('result')} {ack.get('message', '')[:120]}")

    def _instruction(self, ack, text, dry_run):
        plan, why = parse(text, self.skills)
        if plan is None:
            ack.update(accepted=True, result="needs_clarification", message=why)
            return
        ack.update(steps=plan["steps"], plan={k: plan[k] for k in ("steps", "waypoints", "path_m", "end")},
                   llm_summary=f"{plan['skill']} {json.dumps(plan['args'])}" if plan["args"] else plan["skill"])
        if dry_run:
            ack.update(accepted=True, result="dry_run", message="plan only (dry run): " + "; ".join(plan["steps"]))
            return
        self._run_skill(ack, plan)

    def _run_skill(self, ack, plan):
        skill = plan["skill"]
        ack.setdefault("steps", plan["steps"])
        ack.setdefault("plan", {k: plan[k] for k in ("steps", "waypoints", "path_m", "end")})
        with self.lock:
            busy = self.phase != "idle"
            if skill == "abort":
                stopped = self._stop_run("aborted by operator")
                ack.update(accepted=True, result="completed",
                           message="mission stopped; nozzles off" if stopped else "nothing was running")
                return
            if busy:
                ack.update(accepted=False, result="rejected",
                           message=f"busy: {self.phase} ({(self.mission or {}).get('skill')}); abort first")
                return
            if skill == "reset":
                ack.update(accepted=True, result="in_progress", message="restarting the twin (~40 s)")
                self.phase = "resetting"
                self.mission = {"skill": "reset", "ack": ack, "t0": time.time()}
                threading.Thread(target=self._reset, args=(ack,), daemon=True).start()
                return
            args = plan["args"]
            tag = time.strftime("llm_%Y%m%d_%H%M%S")
            env = {**os.environ, "SPIN": str(args["spin_dps"]), "TAG": tag}
            env.pop("VISION", None)
            if args["guidance"] == "vision":
                env["VISION"] = "1"
            env["APPROACH"] = "1" if args.get("approach", True) else "0"
            out = open(f"/root/log/moonfall_mission_{tag}.out", "w")
            self.proc = subprocess.Popen(["bash", DOCK_SH], env=env, stdout=out, stderr=subprocess.STDOUT,
                                         stdin=subprocess.DEVNULL, start_new_session=True)
            self.phase = "running"
            self.mission = {"skill": skill, "args": args, "tag": tag, "ack": ack, "t0": time.time(),
                            "log": f"{RUNS}/{tag}.jsonl", "out": out.name, "stage": "reset"}
            start = "from 10 m on the V-bar" if args.get("approach", True) else "from the hold"
            ack.update(accepted=True, result="in_progress",
                       message=f"interstellar mission started: spin {args['spin_dps']:+g} deg/s on "
                               f"{args['guidance']}, {start}; resetting the twin first (run {tag})")
            threading.Thread(target=self._follow, args=(self.proc, self.mission), daemon=True).start()

    def _stop_run(self, why):
        proc = self.proc
        if proc is None or proc.poll() is not None:
            return False
        self.mission["stopped"] = why
        try:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(5)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        kill_dock_runs()
        return True

    def _reset(self, ack):
        r = subprocess.run(["bash", "-lc", RESET_CMD], capture_output=True, text=True)
        subprocess.run(["bash", "-lc", HUD_CMD], check=False)
        with self.lock:
            ok = r.returncode == 0
            ack.update(result="completed" if ok else "failed",
                       message="twin restarted: moonfall 10 m behind the station on the V-bar, unlatched" if ok
                       else f"restart failed: {(r.stdout + r.stderr)[-200:]}")
            self.phase, self.mission = "idle", None
            self._update(ack)

    def _follow(self, proc, mission):
        ack = mission["ack"]
        while proc.poll() is None:
            row = last_row(mission["log"])
            if row:
                mission["stage"] = row.get("stage")
                mission["row"] = row
                closing = row.get("stage") in ("close", "latch")
                err = 100 * float(row.get("e_truth") or 0)
                if row.get("stage") in ("seek", "approach", "handover", "transfer"):
                    ack["message"] = (f"{row.get('stage')}: {err / 100:.2f} m from the hold point"
                                      + (f", side tag seen {row['fwd_fix_age_s']:.0f} s ago"
                                         if row.get("fwd_fix_age_s") is not None else ", no sighting yet"))
                else:
                    ack["message"] = (f"{row.get('stage')}: {row.get('d', 0):.2f} m stand-off, "
                                      + (f"{err:.0f} cm to the port" if closing else f"true error {err:.1f} cm")
                                      + f", latch {row.get('dock') or '?'}")
                self._update(ack)
            if time.time() - mission["t0"] > MISSION_TIMEOUT_S:
                with self.lock:
                    self._stop_run(f"timed out after {MISSION_TIMEOUT_S:.0f} s")
            time.sleep(1.0)
        verdict, attach = result_of(mission["out"])
        with self.lock:
            if mission.get("stopped"):
                ack.update(result="stopped", message=mission["stopped"])
                subprocess.run(["bash", "-lc", HUD_CMD], check=False)
            elif verdict == "docked":
                ack.update(result="completed", attach_truth=attach,
                           message=(f"docked: attach error {100 * attach[0]:.1f} cm / {attach[1]:.1f} deg "
                                    f"(latch limit 10 cm / 30 deg), run {mission['tag']}") if attach
                           else f"docked, run {mission['tag']}")
            else:
                ack.update(result="failed", message=f"mission ended '{verdict or 'without a result'}', "
                                                    f"run {mission['tag']} (stage {mission.get('stage')})")
            ack["log"] = mission["log"]
            self.proc, self.phase, self.mission = None, "idle", None
            self.done = {"skill": mission["skill"], "result": ack["result"], "message": ack["message"]}
            self._update(ack)

    # ---- outputs ----
    def _set_last(self, ack):
        with self.lock:
            self.last = dict(ack)
        self._publish_status()

    def _update(self, ack):
        """A running command's progress or result; ignored once a newer command is the last."""
        with self.lock:
            if self.last.get("id") == ack.get("id"):
                self.last = dict(ack)
        self._publish_status()

    def _publish_status(self):
        with self.lock:
            m = self.mission
            mission = None if m is None else {k: m.get(k) for k in ("skill", "args", "tag", "stage")}
            if m is not None:
                mission["elapsed_s"] = round(time.time() - m["t0"], 1)
            st = {"robot": "moonfall", "phase": self.phase, "mission": mission,
                  "skills": list(self.skills), "last_operator_command": self.last,
                  "last_mission": self.done}
        self.status_pub.publish(String(data=json.dumps(st, default=str)))

    def _tick(self):
        self._publish_status()
        self.summary_pub.publish(String(data=self.summary()))

    def summary(self):
        st = self.truth.get(CRAFT["station"]["model"])
        ch = self.truth.get(CRAFT["dreams"]["model"])
        if not st or not ch:
            return "moonfall (the moonfall-dreams chaser): no Gazebo truth - the twin is not running or restarting."
        q_s = st["q"]
        rel = qrot(qconj(q_s), ch["p"] - st["p"])
        to_nest = rel - NEST
        spin = np.degrees(st["w"][2])
        latched = "latched to the station" if self.dock_state.startswith("attached") else "not latched"
        with self.lock:
            m = self.mission
            doing = ("idle" if m is None else
                     f"running {m['skill']}" + (f", stage {m.get('stage')}" if m.get("stage") else ""))
            done = self.done
        last = f" Last mission: {done['result']} - {done['message']}." if done and m is None else ""
        side = "below" if rel[2] <= 0 else "above"
        return (f"moonfall (the moonfall-dreams chaser, low lunar orbit twin, sim time {ch['t']:.0f} s) is "
                f"{abs(rel[2]):.2f} m {side} the station's centre along its docking axis, "
                f"{np.hypot(rel[0], rel[1]):.2f} m off that axis, {np.linalg.norm(to_nest):.2f} m from the "
                f"belly port, {latched}. "
                f"Station spin {spin:+.1f} deg/s, chaser yaw rate {np.degrees(ch['w'][2]):+.1f} deg/s, "
                f"relative yaw {np.degrees(yaw_of(ch['q']) - yaw_of(q_s)) % 360:.0f} deg. "
                f"Station at ({st['p'][0]:+.3f}, {st['p'][1]:+.3f}, {st['p'][2]:+.3f}) m in LVLH. "
                f"Supervisor {doing}.{last}")


def kill_dock_runs(grace_s=5.0):
    """TERM every flying moonfall_dock.py (it disarms both craft and exits), KILL what is left."""
    subprocess.run(["pkill", "-TERM", "-f", DOCK_PATTERN], check=False)
    deadline = time.time() + grace_s
    while time.time() < deadline:
        if subprocess.run(["pgrep", "-f", DOCK_PATTERN], capture_output=True).returncode != 0:
            return
        time.sleep(0.25)
    subprocess.run(["pkill", "-KILL", "-f", DOCK_PATTERN], check=False)


def last_row(path):
    try:
        with open(path, "rb") as f:
            f.seek(0, 2)
            f.seek(max(0, f.tell() - 4096))
            lines = f.read().decode(errors="replace").strip().splitlines()
        return json.loads(lines[-1]) if lines else None
    except (OSError, ValueError, IndexError):
        return None


def result_of(out_path):
    """('docked', (m, deg)) from dock.sh's 'RESULT verdict attach_truth' line."""
    try:
        text = open(out_path).read()
    except OSError:
        return None, None
    m = re.findall(r"RESULT (\S+)\s+(?:\(([-\d.]+),\s*([-\d.]+)\)|None)", text)
    if not m:
        return None, None
    verdict, e, a = m[-1]
    return verdict, ((float(e), float(a)) if e else None)


def main():
    rclpy.init()
    node = Supervisor()
    try:
        rclpy.spin(node)
    finally:
        with node.lock:
            node._stop_run("supervisor shut down")
        rclpy.shutdown()


if __name__ == "__main__":
    main()
