#!/usr/bin/env python3
"""One trial of the Kiwanis tour, from the nest, with both hulls logged.

The sentence is:

    xudrone undock and approach tag and fly through hoop and rendezvous

That is the fixed tour: detach, approach the bed tag, swim the hoop, latch
under otter_k. The phrase matcher in coral_instructions.tour_phrase also
requires a boat name on "rendezvous", so this driver publishes the compiled
steps itself. Every trial is that same plan. The host restarts the sim
before invoking this script, which then waits until both hulls are latched
and still, and refuses to fly if that pose does not match the first trial.

Logs, under --out/trial_NN/:
  states.csv     boat (heron_0) and xudrone_1 world pose at 10 Hz
  events.jsonl   /coral/event
  summary.json   initial condition, each step, hoop verdict
  runs/          per-skill trajectory directories written during the trial
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import shutil
import subprocess
import sys
import threading
import time
import uuid

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

SENTENCE = (
    "xudrone undock and approach tag and fly through hoop and rendezvous"
)
BOAT = "heron_0"
AUV = "xudrone_1"
WORLD = "kiwanis_lake"
RUN_ROOT = os.environ.get("UDRONE_RUN_LOG_DIR", "") or "/root/log/udrone_runs"
GZ_ENV = {**os.environ, "GZ_PARTITION": os.environ.get("GZ_PARTITION", "aquatic")}

# Step, terminal event, seconds to wait, whether a held failure may continue.
STEPS = (
    ("dock", "dock_done", 45.0),
    ("approach_tag", "approach_done", 150.0),
    ("hoop", "hoop_done", 360.0),
    ("rendezvous", "rendezvous_done", 260.0),
)


def rpy_from_q(q):
    w, x, y, z = [float(v) for v in q[:4]]
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def dist(a, b):
    return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))


class GzStream:
    def __init__(self, topic, on_line):
        self.topic = topic
        self.on_line = on_line
        self.proc = None
        self._stop = False
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        while not self._stop:
            try:
                self.proc = subprocess.Popen(
                    ["gz", "topic", "-e", "-t", self.topic],
                    stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                    text=True, bufsize=1, env=GZ_ENV,
                )
                for line in self.proc.stdout:
                    if self._stop:
                        break
                    self.on_line(line)
            except Exception:
                pass
            finally:
                self._kill()
            if not self._stop:
                time.sleep(0.5)

    def _kill(self):
        if self.proc is not None and self.proc.poll() is None:
            try:
                self.proc.terminate()
                self.proc.wait(timeout=2)
            except Exception:
                try:
                    self.proc.kill()
                except Exception:
                    pass

    def stop(self):
        self._stop = True
        self._kill()


class GzPoses:
    def __init__(self, world=WORLD):
        self.lock = threading.Lock()
        self.snap = {}
        self.sim_t = None
        self.rx_wall = 0.0
        self._stack = []
        self._msg = {}
        self._cur = None
        self._sec = 0
        self._nsec = 0
        self.stream = GzStream(f"/world/{world}/dynamic_pose/info", self._line)

    def _publish(self):
        if self._msg:
            with self.lock:
                self.snap = self._msg
                self.sim_t = self._sec + self._nsec * 1e-9
                self.rx_wall = time.time()
        self._msg = {}
        self._sec = self._nsec = 0

    def _line(self, line):
        s = line.strip()
        if not s:
            return
        if s.endswith("{"):
            name = s[:-1].strip()
            if not self._stack:
                if name == "header":
                    self._publish()
                elif name == "pose":
                    self._cur = {
                        "name": "",
                        "p": [0.0, 0.0, 0.0],
                        "q": [1.0, 0.0, 0.0, 0.0],
                    }
            elif name == "orientation" and self._cur is not None and self._stack == ["pose"]:
                self._cur["q"] = [0.0, 0.0, 0.0, 0.0]
            self._stack.append(name)
            return
        if s == "}":
            if not self._stack:
                return
            top = self._stack.pop()
            if top == "pose" and not self._stack and self._cur is not None:
                self._msg[self._cur["name"]] = (tuple(self._cur["p"]), tuple(self._cur["q"]))
                self._cur = None
            return
        key, _, val = s.partition(":")
        val = val.strip()
        try:
            if self._stack == ["header", "stamp"]:
                if key == "sec":
                    self._sec = int(val)
                elif key == "nsec":
                    self._nsec = int(val)
            elif self._cur is not None:
                if self._stack == ["pose"] and key == "name":
                    self._cur["name"] = val.strip('"')
                elif self._stack == ["pose", "position"] and key in ("x", "y", "z"):
                    self._cur["p"]["xyz".index(key)] = float(val)
                elif self._stack == ["pose", "orientation"] and key in ("w", "x", "y", "z"):
                    self._cur["q"]["wxyz".index(key)] = float(val)
        except ValueError:
            pass

    def read(self, *names):
        with self.lock:
            fresh = self.sim_t is not None and (time.time() - self.rx_wall) < 1.0
            return fresh, self.sim_t, [self.snap.get(n) for n in names]

    def stop(self):
        self.stream.stop()


class LatchState:
    def __init__(self, topic="/model/heron_0/udrone_dock/state"):
        self.state = None
        self.stream = GzStream(topic, self._line)

    def _line(self, line):
        s = line.strip()
        if s.startswith("data:"):
            self.state = s.partition(":")[2].strip().strip('"')

    def stop(self):
        self.stream.stop()


class Coral(Node):
    def __init__(self):
        super().__init__("coral_baseline_tour")
        self.pub = self.create_publisher(String, "/coral/command", 10)
        self.events = []
        self.status = None
        self.create_subscription(String, "/coral/event", self._on_evt, 10)
        self.create_subscription(String, "/coral/status", self._on_sts, 10)

    def _on_evt(self, m):
        try:
            self.events.append(json.loads(m.data))
        except ValueError:
            pass

    def _on_sts(self, m):
        try:
            self.status = json.loads(m.data)
        except ValueError:
            pass

    def send(self, cmd):
        self.pub.publish(String(data=json.dumps(cmd)))


class StateLog:
    COLS = (
        "t_rel", "t_wall", "t_sim", "latch", "phase",
        "boat_x", "boat_y", "boat_z", "boat_roll", "boat_pitch", "boat_yaw",
        "boat_vx", "boat_vy", "boat_vz",
        "auv_x", "auv_y", "auv_z", "auv_roll", "auv_pitch", "auv_yaw",
        "auv_vx", "auv_vy", "auv_vz",
    )

    def __init__(self, path, poses, latch, status_fn):
        self.path = path
        self.poses = poses
        self.latch = latch
        self.status_fn = status_fn
        self.t0 = time.time()
        self._stop = False
        self._prev = None
        self.rows = 0
        self._f = open(path, "w", newline="")
        self._w = csv.writer(self._f)
        self._w.writerow(self.COLS)
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _pose_bits(self, pose):
        if pose is None:
            return [""] * 6
        xyz, q = pose
        rpy = rpy_from_q(q)
        return [f"{v:.4f}" for v in (*xyz, *rpy)]

    def _run(self):
        while not self._stop:
            fresh, sim_t, (boat, auv) = self.poses.read(BOAT, AUV)
            now = time.time()
            phase = ""
            st = self.status_fn()
            if st:
                phase = st.get("phase") or ""
            bvel = ["", "", ""]
            avel = ["", "", ""]
            if self._prev and fresh and boat and auv and self._prev[1] and self._prev[2]:
                dt = now - self._prev[0]
                if dt > 1e-3:
                    bvel = [f"{(boat[0][i] - self._prev[1][0][i]) / dt:.4f}" for i in range(3)]
                    avel = [f"{(auv[0][i] - self._prev[2][0][i]) / dt:.4f}" for i in range(3)]
            if fresh:
                self._prev = (now, boat, auv)
            row = [
                f"{now - self.t0:.3f}",
                f"{now:.3f}",
                "" if sim_t is None else f"{sim_t:.3f}",
                self.latch.state or "",
                phase,
                *self._pose_bits(boat),
                *bvel,
                *self._pose_bits(auv),
                *avel,
            ]
            self._w.writerow(row)
            self.rows += 1
            if self.rows % 10 == 0:
                self._f.flush()
            time.sleep(0.1)

    def stop(self):
        self._stop = True
        self.thread.join(timeout=2)
        self._f.flush()
        self._f.close()


def spin_for(node, seconds):
    end = time.time() + seconds
    while time.time() < end and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)


def xyz_of(pose):
    if pose is None:
        return None
    return tuple(round(float(v), 4) for v in pose[0])


def yaw_of(pose):
    if pose is None:
        return None
    return rpy_from_q(pose[1])[2]


def wait_ic(node, poses, latch, timeout):
    """Latched, still, and not busy. Returns the pose snapshot or an error."""
    quiet_since = None
    anchor = None
    end = time.time() + timeout
    while time.time() < end and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
        fresh, sim_t, (boat, auv) = poses.read(BOAT, AUV)
        st = node.status or {}
        latch_state = latch.state or st.get("latch")
        ok = (
            fresh and boat is not None and auv is not None
            and latch_state == "attached"
            and not st.get("busy")
            and dist(boat[0], auv[0]) < 0.6
        )
        moved = True
        if ok and anchor is not None:
            moved = dist(boat[0], anchor[0][0]) > 0.05 or dist(auv[0], anchor[1][0]) > 0.05
        if not ok or moved:
            quiet_since = time.time() if ok else None
            anchor = (boat, auv) if ok else None
            continue
        if quiet_since is not None and time.time() - quiet_since >= 3.0:
            return {
                "ok": True,
                "sim_t": sim_t,
                "latch": latch_state,
                "boat_xyz": xyz_of(boat),
                "auv_xyz": xyz_of(auv),
                "boat_yaw": yaw_of(boat),
                "auv_yaw": yaw_of(auv),
                "phase": st.get("phase"),
            }
    fresh, sim_t, (boat, auv) = poses.read(BOAT, AUV)
    return {
        "ok": False,
        "reason": "initial condition did not settle",
        "sim_t": sim_t,
        "latch": latch.state,
        "status": node.status,
        "boat_xyz": xyz_of(boat),
        "auv_xyz": xyz_of(auv),
    }


def yaw_delta(a, b):
    if a is None or b is None:
        return 999.0
    d = (a - b + math.pi) % (2.0 * math.pi) - math.pi
    return abs(d)


def matches_ref(ic, ref):
    if not ref:
        return True, ""
    for key in ("boat_xyz", "auv_xyz"):
        a, b = ic.get(key), ref.get(key)
        if not a or not b:
            return False, f"missing {key}"
        if math.hypot(a[0] - b[0], a[1] - b[1]) > 0.25:
            return False, f"{key} horizontal {math.hypot(a[0] - b[0], a[1] - b[1]):.3f} m"
        if abs(a[2] - b[2]) > 0.15:
            return False, f"{key} vertical {a[2] - b[2]:+.3f} m"
    if yaw_delta(ic.get("auv_yaw"), ref.get("auv_yaw")) > math.radians(20):
        return False, "auv yaw differs"
    return True, ""


def dump_events(path, events, start_n):
    with open(path, "a", encoding="utf-8") as handle:
        for ev in events[start_n:]:
            handle.write(json.dumps(ev) + "\n")
    return len(events)


def send_and_wait(node, cmd, terminal, timeout, event_path, cursor):
    print(f"SEND {json.dumps(cmd)}", flush=True)
    node.send(cmd)
    sent = time.time()
    deadline = sent + timeout
    resent = False
    found = None
    while time.time() < deadline and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
        if not resent and time.time() - sent > 3.0 and found is None:
            if not any(e.get("id") == cmd["id"] and e.get("type") == "accepted" for e in node.events):
                print(f"RESEND {cmd['id']}", flush=True)
                node.send(cmd)
            resent = True
        for ev in node.events:
            if ev.get("id") != cmd["id"]:
                continue
            if ev.get("type") == terminal:
                found = ev
                break
        if found:
            break
    cursor = dump_events(event_path, node.events, cursor)
    return found, cursor


def step_ok(kind, ev):
    if ev is None:
        return False, "timeout"
    if ev.get("type") == "rejected":
        return False, ev.get("reason") or "rejected"
    if kind == "dock":
        if ev.get("state") not in (None, "detached"):
            return False, f"latch {ev.get('state')}"
        return True, ""
    if kind == "approach_tag":
        if ev.get("failed") or not ev.get("arrived", False):
            return False, str(ev.get("failed") or "did not arrive")
        return True, ""
    if kind == "hoop":
        # A held miss stays armed and the tour continues, matching the bridge.
        if ev.get("failed") and not ev.get("held"):
            return False, str(ev.get("failed"))
        return True, ""
    if kind == "rendezvous":
        if ev.get("failed"):
            return False, str(ev.get("failed"))
        return True, ""
    return True, ""


def copy_runs(dest, since_wall):
    os.makedirs(dest, exist_ok=True)
    try:
        names = os.listdir(RUN_ROOT)
    except OSError:
        return []
    copied = []
    for name in names:
        src = os.path.join(RUN_ROOT, name)
        if not os.path.isdir(src):
            continue
        if os.path.getmtime(src) + 1.0 < since_wall:
            continue
        shutil.copytree(src, os.path.join(dest, name), dirs_exist_ok=True)
        copied.append(name)
    return copied


def write_json(path, obj):
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(obj, handle, indent=2)
        handle.write("\n")


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument("--trial", type=int, required=True)
    p.add_argument("--out", required=True)
    args = p.parse_args(argv)

    os.makedirs(args.out, exist_ok=True)
    trial_dir = os.path.join(args.out, f"trial_{args.trial:02d}")
    os.makedirs(trial_dir, exist_ok=True)
    campaign_path = os.path.join(args.out, "campaign.json")
    if not os.path.isfile(campaign_path):
        write_json(campaign_path, {
            "sentence": SENTENCE,
            "plan": ["dock detach", "approach_tag", "hoop on_fail=hold", "rendezvous"],
            "compiler": (
                "Published the compiled tour. tour_phrase() also requires a "
                "boat name beside rendezvous, which this sentence omits."
            ),
            "world": WORLD,
            "boat_model": BOAT,
            "auv_model": AUV,
            "same_ic": "simctl restart, then latched and still, matching trial 1",
        })

    poses = GzPoses()
    latch = LatchState()
    rclpy.init()
    node = Coral()
    spin_for(node, 1.0)
    log = StateLog(
        os.path.join(trial_dir, "states.csv"),
        poses, latch, lambda: node.status,
    )
    event_path = os.path.join(trial_dir, "events.jsonl")
    started = time.time()
    summary = {
        "trial": args.trial,
        "sentence": SENTENCE,
        "started_wall": started,
    }
    rc = 1
    try:
        ic = wait_ic(node, poses, latch, 180.0)
        summary["ic"] = ic
        print(f"IC {json.dumps(ic)}", flush=True)
        if not ic.get("ok"):
            summary["result"] = "ic_timeout"
            rc = 2
            return rc
        ref_path = os.path.join(args.out, "ic_ref.json")
        ref = None
        if os.path.isfile(ref_path):
            with open(ref_path, encoding="utf-8") as handle:
                ref = json.load(handle)
        same, why = matches_ref(ic, ref)
        summary["ic_match"] = {"ok": same, "why": why}
        if ref is None:
            write_json(ref_path, ic)
        elif not same:
            summary["result"] = "ic_mismatch"
            print(f"IC_MISMATCH {why}", flush=True)
            rc = 2
            return rc

        cursor = 0
        summary["steps"] = []
        chain = True
        for kind, terminal, timeout in STEPS:
            cid = f"b{args.trial:02d}-{kind[:4]}-{uuid.uuid4().hex[:6]}"
            cmd = {"type": kind, "id": cid}
            if kind == "dock":
                cmd["action"] = "detach"
            elif kind == "hoop":
                cmd["on_fail"] = "hold"
            t0 = time.time()
            ev, cursor = send_and_wait(node, cmd, terminal, timeout, event_path, cursor)
            ok, why = step_ok(kind, ev)
            rec = {
                "type": kind,
                "id": cid,
                "ok": ok,
                "why": why,
                "wall_s": round(time.time() - t0, 2),
                "event": ev,
            }
            summary["steps"].append(rec)
            print(f"STEP {kind} ok={ok} why={why}", flush=True)
            if kind == "hoop":
                verdict_src = os.environ.get("UDRONE_HOOP_VERDICT", "/tmp/coral_hoop_verdict.json")
                if os.path.isfile(verdict_src):
                    shutil.copy(verdict_src, os.path.join(trial_dir, "hoop_verdict.json"))
            if not ok:
                chain = False
                break
        summary["chain_complete"] = chain
        hoop = next((s for s in summary["steps"] if s["type"] == "hoop"), None)
        summary["hoop_pass"] = bool(hoop and hoop.get("event") and hoop["event"].get("hoop_pass"))
        rdv = next((s for s in summary["steps"] if s["type"] == "rendezvous"), None)
        summary["latched"] = bool(rdv and rdv.get("ok"))
        summary["result"] = "complete" if chain else "incomplete"
        rc = 0 if chain else 1
        if node.status and node.status.get("busy"):
            abort = {"type": "abort", "id": f"b{args.trial:02d}-abort", "reason": "baseline trial end"}
            node.send(abort)
            spin_for(node, 2.0)
            cursor = dump_events(event_path, node.events, cursor)
        return rc
    finally:
        summary["ended_wall"] = time.time()
        summary["duration_s"] = round(time.time() - started, 2)
        summary["state_rows"] = log.rows
        try:
            summary["runs"] = copy_runs(os.path.join(trial_dir, "runs"), started)
        except Exception as ex:
            summary["runs_error"] = str(ex)
        fresh, sim_t, (boat, auv) = poses.read(BOAT, AUV)
        summary["final"] = {
            "sim_t": sim_t,
            "latch": latch.state,
            "boat_xyz": xyz_of(boat),
            "auv_xyz": xyz_of(auv),
            "status": node.status,
        }
        write_json(os.path.join(trial_dir, "summary.json"), summary)
        with open(os.path.join(args.out, "index.jsonl"), "a", encoding="utf-8") as handle:
            handle.write(json.dumps({
                "trial": args.trial,
                "result": summary.get("result"),
                "chain_complete": summary.get("chain_complete"),
                "hoop_pass": summary.get("hoop_pass"),
                "latched": summary.get("latched"),
                "duration_s": summary.get("duration_s"),
                "ic": (summary.get("ic") or {}).get("auv_xyz"),
            }) + "\n")
        print(f"TRIAL_DONE {args.trial} {summary.get('result')} rows={log.rows}", flush=True)
        log.stop()
        poses.stop()
        latch.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
