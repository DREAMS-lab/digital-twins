#!/usr/bin/env python3
"""southpole mission supervisor: the LLM stack's door into the lunar south pole twin.

Speaks the dreams_llm_ros2 mission-supervisor contract for callsign southpole, so
dreams_mcp (instruct, propose_flight, the panel's agent) drives it like any robot:

  in   /southpole/mission_supervisor/operator_command  std_msgs/String JSON
       {type: instruction | abort | rtl | land | hold | reset, id, source, reason,
        text, dry_run}
  out  /southpole/mission_supervisor/status            std_msgs/String JSON, 1 Hz and on
       change: {robot, phase, mission, last_operator_command: {id, type, accepted,
       result, message, plan, steps, ...}}
       /southpole/drone_context/summary                std_msgs/String, 1 Hz paragraph

Instructions are parsed by lunar_skills (the registry vocabulary); a mission runs
ops/run_mission.sh (twin reset with the GUI and HUD, then ros/moonbase_mission.py)
in its own session and is followed through its JSONL log. Results: dry_run,
needs_clarification, rejected, in_progress, completed, failed, stopped.
"""
import json
import math
import os
import re
import signal
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from lunar_skills import load_skills, parse

NS = "/southpole"
HOME_DIR = "/root/lunar_south_pole"
RUN_SH = f"{HOME_DIR}/ops/run_mission.sh"
RUNS = f"{HOME_DIR}/runs"
RESET_CMD = "stop_lunar.sh; sleep 2; start_lunar.sh && sleep 30"
MISSION_PATTERN = "[m]oonbase_mission.py"
MISSION_TIMEOUT_S = 1500.0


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
        self.rover, self.hopper = {}, {}
        self.t_state = 0.0
        self.site = self._site()
        self.base = self.site.get("moonbase")
        self.create_subscription(String, "/rover/state", lambda m: self._state(self.rover, m), 10)
        self.create_subscription(String, "/dreams/state", lambda m: self._state(self.hopper, m), 10)
        self.rcmd = self.create_publisher(String, "/rover/cmd", 10)
        self.hcmd = self.create_publisher(String, "/dreams/cmd", 10)
        self.status_pub = self.create_publisher(String, "mission_supervisor/status", 10)
        self.summary_pub = self.create_publisher(String, "drone_context/summary", 10)
        self.create_subscription(String, "mission_supervisor/operator_command", self._on_command, 10)
        self.create_timer(1.0, self._tick)
        self.get_logger().info(f"southpole supervisor up: skills {list(self.skills)}")

    @staticmethod
    def _site():
        try:
            return json.load(open(f"{HOME_DIR}/terrain/site.json"))
        except (OSError, ValueError):
            return {}

    def _state(self, d, m):
        try:
            d.clear()
            d.update(json.loads(m.data))
            self.t_state = time.time()
        except ValueError:
            pass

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
                           message=f"southpole does not take '{kind}'; send an instruction such as "
                                   "\"execute south pole moonbase mission\", or abort / reset")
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
                self._halt()
                ack.update(accepted=True, result="completed",
                           message="mission stopped; hopper holding, rover stopped" if stopped
                           else "nothing was running; hopper told to hold, rover to stop")
                return
            if busy:
                ack.update(accepted=False, result="rejected",
                           message=f"busy: {self.phase} ({(self.mission or {}).get('skill')}); abort first")
                return
            if skill == "reset":
                ack.update(accepted=True, result="in_progress", message="restarting the twin (~60 s)")
                self.phase = "resetting"
                self.mission = {"skill": "reset", "ack": ack, "t0": time.time()}
                threading.Thread(target=self._reset, args=(ack,), daemon=True).start()
                return
            args = plan["args"]
            if not args["reset"]:
                h = self.hopper
                if not (h.get("mode") == "docked" and str(h.get("pad", "")).startswith("attach")):
                    ack.update(accepted=False, result="rejected",
                               message=f"from here needs moonfall latched on the rover (it is {h.get('mode') or 'silent'}"
                                       f", pad {h.get('pad') or '?'}); reset or fly with the reset")
                    return
            tag = time.strftime("llm_%Y%m%d_%H%M%S")
            env = {**os.environ, "TAG": tag, "ALT": f"{args['alt_m']:g}", "RADIUS": f"{args['radius_m']:g}",
                   "POINTS": str(args["points"]), "RESET": "1" if args["reset"] else "0"}
            os.makedirs(RUNS, exist_ok=True)
            out = open(f"/root/log/lunar_mission_{tag}.out", "w")
            self.proc = subprocess.Popen(["bash", RUN_SH], env=env, stdout=out, stderr=subprocess.STDOUT,
                                         stdin=subprocess.DEVNULL, start_new_session=True)
            self.phase = "running"
            self.mission = {"skill": skill, "args": args, "tag": tag, "ack": ack, "t0": time.time(),
                            "log": f"{RUNS}/{tag}.jsonl", "out": out.name,
                            "stage": "reset" if args["reset"] else "takeoff"}
            ack.update(accepted=True, result="in_progress",
                       message=(f"moonbase mission started: survey ring {args['radius_m']:g} m round the base at "
                                f"{args['alt_m']:g} m, {args['points']} points; "
                                + ("resetting the twin first" if args["reset"] else "from here")
                                + f" (run {tag})"))
            threading.Thread(target=self._follow, args=(self.proc, self.mission), daemon=True).start()

    def _halt(self):
        for _ in range(3):
            self.hcmd.publish(String(data="hold"))
            self.rcmd.publish(String(data="stop"))
            time.sleep(0.05)

    def _stop_run(self, why):
        proc = self.proc
        if proc is None or proc.poll() is not None:
            return False
        self.mission["stopped"] = why
        try:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(8)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        subprocess.run(["pkill", "-TERM", "-f", MISSION_PATTERN], check=False)
        return True

    def _reset(self, ack):
        r = subprocess.run(["bash", "-lc", RESET_CMD], capture_output=True, text=True)
        with self.lock:
            ok = r.returncode == 0
            ack.update(result="completed" if ok else "failed",
                       message="twin restarted: rover at the landing site, moonfall latched on its pad" if ok
                       else f"restart failed: {(r.stdout + r.stderr)[-200:]}")
            self.phase, self.mission = "idle", None
            self._update(ack)

    def _follow(self, proc, mission):
        ack = mission["ack"]
        while proc.poll() is None:
            stage = last_stage(mission["out"])
            row = last_row(mission["log"])
            if row:
                mission["stage"], mission["row"] = row.get("stage"), row
                ack["message"] = progress(row)
            elif stage:
                mission["stage"] = stage
                ack["message"] = {"reset": "resetting the twin (Gazebo, both PX4s, GUI, HUD)",
                                  "wait": "waiting for the rover and the hopper executors",
                                  "fly": "arming moonfall on the rover's pad"}.get(stage, stage)
            self._update(ack)
            if time.time() - mission["t0"] > MISSION_TIMEOUT_S:
                with self.lock:
                    self._stop_run(f"timed out after {MISSION_TIMEOUT_S:.0f} s")
                    self._halt()
            time.sleep(1.0)
        verdict, info = result_of(mission["out"])
        with self.lock:
            if mission.get("stopped"):
                ack.update(result="stopped", message=mission["stopped"])
            elif verdict == "completed":
                ack.update(result="completed", outcome=info,
                           message=(f"moonbase surveyed: {mission['args']['points']} ring points flown, moonfall "
                                    f"latched on the rover {info.get('rover_to_apron_m', '?')} m from the apron after "
                                    f"{info.get('t', '?')} s of flight, run {mission['tag']}"))
            else:
                ack.update(result="failed", outcome=info,
                           message=f"mission ended '{verdict or 'without a result'}'"
                                   + (f": {info['why']}" if info.get("why") else "")
                                   + f", run {mission['tag']} (stage {mission.get('stage')})")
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
            st = {"robot": "southpole", "phase": self.phase, "mission": mission,
                  "skills": list(self.skills), "last_operator_command": self.last,
                  "last_mission": self.done}
        self.status_pub.publish(String(data=json.dumps(st, default=str)))

    def _tick(self):
        self._publish_status()
        self.summary_pub.publish(String(data=self.summary()))

    def summary(self):
        r, h = self.rover.get("p"), self.hopper.get("p")
        if not r or not h or time.time() - self.t_state > 5.0:
            return ("southpole (the lunar south pole twin: a rover carrying the moonfall hopper): no vehicle "
                    "state - the twin is not running or restarting.")
        b = self.base
        far = (lambda p: f", {math.dist(p[:2], (b['x'], b['y'])):.0f} m from the moonbase centre") if b else (lambda p: "")
        apron = (f", {math.dist(r[:2], (b['apron']['x'], b['apron']['y'])):.1f} m from its apron") if b else ""
        hz = f"{h[2] - b['z']:.1f} m above the base pad" if b else f"z {h[2]:.1f} m"
        with self.lock:
            m = self.mission
            doing = ("idle" if m is None else
                     f"running {m['skill']}" + (f", stage {m.get('stage')}" if m.get("stage") else ""))
            done = self.done
        last = f" Last mission: {done['result']} - {done['message']}." if done and m is None else ""
        sun = self.site.get("sun") or {}
        return (f"southpole (lunar south pole twin, {self.site.get('name', 'south pole site')}, sun "
                f"{sun.get('elevation_deg', '?')} deg above the horizon at azimuth {sun.get('azimuth_deg', '?')}): "
                f"the rover is {self.rover.get('mode', '?')} at ({r[0]:.1f}, {r[1]:.1f}){far(r)}{apron}; "
                f"moonfall is {self.hopper.get('mode', '?')} (pad {self.hopper.get('pad', '?')}) at "
                f"({h[0]:.1f}, {h[1]:.1f}), {hz}{far(h)}. "
                + (f"The DeepGIS lunar base stands at ({b['x']:.0f}, {b['y']:.0f}). " if b else "")
                + f"Supervisor {doing}.{last}")


def progress(row):
    st, note = row.get("stage"), row.get("note") or ""
    hb, hz, ra = row.get("hopper_to_base_m"), row.get("hopper_height_m"), row.get("rover_to_apron_m")
    rover = f"rover {row.get('rover_mode') or '?'}" + (f" {ra:.1f} m from the apron" if ra is not None else "")
    if st == "takeoff":
        return f"takeoff: moonfall leaving the rover's pad (pad {row.get('pad') or '?'}); {rover}"
    if st == "transit":
        return f"transit: moonfall to ring point 1 of {row.get('ring_n')}, {hb} m from the base at {hz} m; {rover}"
    if st == "survey":
        return f"survey: {note}, moonfall {hb} m from the base at {hz} m; {rover}"
    if st in ("return", "land"):
        return f"{st}: {note}; moonfall {hz} m above the base pad; {rover}"
    return f"{st}: {note}"


def last_row(path):
    try:
        with open(path, "rb") as f:
            f.seek(0, 2)
            f.seek(max(0, f.tell() - 4096))
            lines = f.read().decode(errors="replace").strip().splitlines()
        return json.loads(lines[-1]) if lines else None
    except (OSError, ValueError, IndexError):
        return None


def last_stage(out_path):
    try:
        m = re.findall(r"^STAGE (\w+)", open(out_path).read(), re.M)
    except OSError:
        return None
    return m[-1] if m else None


def result_of(out_path):
    """(verdict, info) from the 'RESULT verdict json' line."""
    try:
        text = open(out_path).read()
    except OSError:
        return None, {}
    m = re.findall(r"^RESULT (\S+) (.*)$", text, re.M)
    if not m:
        return None, {}
    verdict, info = m[-1]
    try:
        return verdict, json.loads(info)
    except ValueError:
        return verdict, {}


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
