#!/usr/bin/env python3
"""One full-paper episode: boat circle ∥ AUV tour, with 10 Hz pose logs.

Mission spec (paper §dbf):
  - Circle (20 m diameter, 0.5 m/s, ccw) starts when detach is done and
    stops when rendezvous ends (abort).
  - AUV lane: detach → approach_tag → hoop (on_fail=hold) → rendezvous.
  - Short mode (--short): detach → circle ∥ rendezvous (no tag/hoop).

θ is read from UDRONE_THETA_FILE by coral_behaviours when skills start.
This driver publishes typed /coral/command steps (language is separate).

Logs under --out/episode_NN/ or --out/candidate_NN/:
  states.csv, events.jsonl, summary.json, runs/,
  views/{gz,hud,manifest.csv}  (Gazebo viewport + HUD, for synced GIFs)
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

try:
    from episode_view_recorder import ViewRecorder
except ImportError:
    ViewRecorder = None  # type: ignore

sys.path.insert(0, os.environ.get("UDRONE_BEHAVIOURS", "/root/udrone_boat/behaviours"))
import skill_registry  # noqa: E402
import theta as th  # noqa: E402

MISSION = skill_registry.load_mission(os.environ.get("UDRONE_MISSION", "kiwanis_full"))
SENTENCE = MISSION["sentence"]
BOAT = MISSION["models"]["boat"]
AUV = MISSION["models"]["auv"]
WORLD = MISSION["models"]["gz_world"]
RUN_ROOT = os.environ.get("UDRONE_RUN_LOG_DIR", "") or "/root/log/udrone_runs"
GZ_ENV = {**os.environ, "GZ_PARTITION": os.environ.get("GZ_PARTITION", "aquatic")}
THETA_PATH = os.environ.get(
    "UDRONE_THETA_FILE", "/root/udrone_boat/behaviours/theta.json",
)
CIRCLE = MISSION["lanes"]["otter_k"][0]


def auv_lane(variant):
    """(skill, args, terminal event, timeout_s) for the AUV lane.

    variant: None / "full", a mission variant name, or a bool (True = short).
    """
    if isinstance(variant, bool):
        variant = "short" if variant else None
    if variant == "full":
        variant = None
    steps = skill_registry.mission_lane(MISSION, "xudrone", variant)
    return [(s["skill"], dict(s.get("args") or {}), s["terminal"], float(s["timeout_s"]))
            for s in steps]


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
    def __init__(self, name="coral_mission_circle"):
        super().__init__(name)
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


def dump_events(path, events, start_n):
    with open(path, "a", encoding="utf-8") as handle:
        for ev in events[start_n:]:
            handle.write(json.dumps(ev) + "\n")
    return len(events)


def send_and_wait(node, cmd, terminal, timeout, event_path, cursor,
                  also_watch=None):
    """Wait for terminal on cmd.id; also_watch is (id, terminals) optional."""
    print(f"SEND {json.dumps(cmd)}", flush=True)
    node.send(cmd)
    sent = time.time()
    deadline = sent + timeout
    resent = False
    found = None
    side = None
    while time.time() < deadline and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
        if not resent and time.time() - sent > 3.0 and found is None:
            if not any(e.get("id") == cmd["id"] and e.get("type") == "accepted"
                       for e in node.events):
                print(f"RESEND {cmd['id']}", flush=True)
                node.send(cmd)
            resent = True
        for ev in node.events:
            if found is None and ev.get("id") == cmd["id"] and ev.get("type") == terminal:
                found = ev
            if also_watch is not None:
                wid, wterms = also_watch
                if side is None and ev.get("id") == wid and ev.get("type") in wterms:
                    side = ev
        if found:
            break
    cursor = dump_events(event_path, node.events, cursor)
    return found, side, cursor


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
        if ev.get("failed") and not ev.get("held"):
            return False, str(ev.get("failed"))
        return True, ""
    if kind == "rendezvous":
        if ev.get("failed"):
            return False, str(ev.get("failed"))
        return True, ""
    if kind == "circle":
        return ev.get("type") in ("circle_done", "circle_lap", "accepted"), ""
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


def theta_hash():
    """Value digest, the same as CEM records and registry incumbents use."""
    if not os.path.isfile(THETA_PATH):
        return None
    return th.sha256(path=THETA_PATH)


def load_theta():
    if not os.path.isfile(THETA_PATH):
        return None
    with open(THETA_PATH, encoding="utf-8") as f:
        return json.load(f)


def abort_all(node, tag):
    node.send({"type": "abort", "id": f"{tag}-abort", "reason": "episode end"})
    spin_for(node, 2.0)


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument("--episode", type=int, default=0)
    p.add_argument("--out", required=True)
    p.add_argument("--prefix", default="episode", help="folder prefix episode|candidate|block")
    p.add_argument("--diameter", type=float, default=float(CIRCLE["args"]["diameter_m"]))
    p.add_argument("--speed", type=float, default=float(CIRCLE["args"]["speed_mps"]))
    p.add_argument("--direction", default=CIRCLE["args"]["direction"], choices=("ccw", "cw"))
    p.add_argument("--short", action="store_true",
                   help="detach + circle∥rendezvous only (same as --variant short)")
    p.add_argument("--variant", default="full",
                   choices=["full"] + sorted(MISSION.get("variants") or {}),
                   help="mission variant (registry missions/*.yaml)")
    p.add_argument("--ic-phase-s", type=float, default=0.0,
                   help="circle this many sim seconds with xudrone attached before the lane")
    p.add_argument("--circle-laps", type=float, default=float(CIRCLE["laps_budget"]),
                   help="laps budget; aborted when rendezvous ends")
    p.add_argument("--skip-ic-match", action="store_true")
    p.add_argument("--id", default="", help="optional record id")
    p.add_argument(
        "--record-views", dest="record_views", action="store_true", default=None,
        help="record Gazebo viewport + HUD under views/ (default on)",
    )
    p.add_argument(
        "--no-record-views", dest="record_views", action="store_false",
        help="disable Gazebo/HUD frame capture",
    )
    p.add_argument("--view-hz", type=float, default=2.0,
                   help="Gazebo/HUD capture rate (Hz)")
    args = p.parse_args(argv)
    if args.short:
        args.variant = "short"
    args.short = args.variant == "short"
    if args.record_views is None:
        args.record_views = os.environ.get("UDRONE_RECORD_VIEWS", "1") not in (
            "0", "false", "no",
        )

    os.makedirs(args.out, exist_ok=True)
    ep_dir = os.path.join(args.out, f"{args.prefix}_{args.episode:02d}")
    os.makedirs(ep_dir, exist_ok=True)

    lane = auv_lane(args.variant)
    provenance = skill_registry.provenance(MISSION)
    campaign_path = os.path.join(args.out, "campaign.json")
    if not os.path.isfile(campaign_path):
        write_json(campaign_path, {
            "sentence": SENTENCE,
            "plan": {
                "otter_k": ["circle after detach, abort at rendezvous end"],
                "xudrone": [
                    " ".join([skill] + [f"{k}={v}" for k, v in a.items()])
                    for skill, a, _t, _s in lane
                ],
            },
            "variant": args.variant,
            "registry": provenance,
            "circle": {
                "diameter_m": args.diameter,
                "speed_mps": args.speed,
                "direction": args.direction,
            },
            "world": WORLD,
            "boat_model": BOAT,
            "auv_model": AUV,
            "theta_file": THETA_PATH,
        })

    poses = GzPoses()
    latch = LatchState()
    rclpy.init()
    node = Coral()
    spin_for(node, 1.0)
    # Clear leftover boat/AUV jobs from prior runs.
    abort_all(node, f"{args.prefix}{args.episode:02d}-pre")
    spin_for(node, 1.0)

    log = StateLog(
        os.path.join(ep_dir, "states.csv"),
        poses, latch, lambda: node.status,
    )
    views = None
    if args.record_views and ViewRecorder is not None:
        views = ViewRecorder(
            os.path.join(ep_dir, "views"),
            t0=log.t0,
            hz=args.view_hz,
        )
        views.start()
        print(f"views recording gz_wid={views.gz_wid} hz={args.view_hz}", flush=True)
    elif args.record_views and ViewRecorder is None:
        print("views: episode_view_recorder unavailable", flush=True)
    event_path = os.path.join(ep_dir, "events.jsonl")
    started = time.time()
    summary = {
        "id": args.id or f"{args.prefix}-{args.episode:02d}",
        "episode": args.episode,
        "sentence": SENTENCE,
        "short": bool(args.short),
        "variant": args.variant,
        "ic_phase_s": args.ic_phase_s,
        "circle": {
            "diameter_m": args.diameter,
            "speed_mps": args.speed,
            "direction": args.direction,
            "laps": args.circle_laps,
        },
        "theta_sha256": theta_hash(),
        "theta": load_theta(),
        "registry": provenance,
        "started_wall": started,
    }
    rc = 1
    circle_id = None
    mission_t0 = None
    try:
        ic = wait_ic(node, poses, latch, 180.0)
        summary["ic"] = ic
        print(f"IC {json.dumps(ic)}", flush=True)
        if not ic.get("ok"):
            summary["result"] = "ic_timeout"
            rc = 2
            return rc
        if not args.skip_ic_match:
            ref_path = os.path.join(args.out, "ic_ref.json")
            ref = None
            if os.path.isfile(ref_path):
                with open(ref_path, encoding="utf-8") as handle:
                    ref = json.load(handle)
            if ref is None:
                write_json(ref_path, ic)

        cursor = 0
        summary["steps"] = []
        chain = True

        def start_circle(cursor):
            cid = f"{args.prefix[0]}{args.episode:02d}-circ-{uuid.uuid4().hex[:6]}"
            ccmd = {
                "type": "circle",
                "id": cid,
                "diameter_m": args.diameter,
                "speed_mps": args.speed,
                "laps": args.circle_laps,
                "direction": args.direction,
                "through_pose": bool(CIRCLE["args"].get("through_pose", True)),
            }
            print(f"SEND {json.dumps(ccmd)}", flush=True)
            node.send(ccmd)
            spin_for(node, 1.0)
            cursor = dump_events(event_path, node.events, cursor)
            summary["circle_id"] = cid
            summary["steps"].append({
                "type": "circle", "id": cid, "ok": True,
                "why": "started", "wall_s": 0.0, "event": None,
            })
            return cid, cursor

        if args.ic_phase_s > 0:
            # Circle with xudrone attached, then start the lane from that pose.
            circle_id, cursor = start_circle(cursor)
            _f, sim0, _p = poses.read(BOAT, AUV)
            wall_end = time.time() + 4.0 * args.ic_phase_s + 30.0
            sim_now = sim0
            while rclpy.ok() and time.time() < wall_end:
                rclpy.spin_once(node, timeout_sec=0.1)
                _f, sim_now, _p = poses.read(BOAT, AUV)
                if sim0 is not None and sim_now is not None and sim_now - sim0 >= args.ic_phase_s:
                    break
            _f, sim_now, (boat, auv) = poses.read(BOAT, AUV)
            summary["ic_phase"] = {
                "phase_s": args.ic_phase_s,
                "sim_elapsed": None if sim0 is None or sim_now is None else round(sim_now - sim0, 2),
                "boat_xyz": xyz_of(boat), "auv_xyz": xyz_of(auv),
                "boat_yaw": yaw_of(boat) if boat is not None else None,
            }
            print(f"IC_PHASE {json.dumps(summary['ic_phase'])}", flush=True)

        mission_t0 = time.time()
        for kind, step_args, terminal, timeout in lane:
            cid = f"{args.prefix[0]}{args.episode:02d}-{kind[:4]}-{uuid.uuid4().hex[:6]}"
            cmd = {"type": kind, "id": cid, **step_args}

            t0 = time.time()
            _f, sim_a, _p = poses.read(BOAT, AUV)
            ev, _side, cursor = send_and_wait(
                node, cmd, terminal, timeout, event_path, cursor,
            )
            _f, sim_b, (boat, auv) = poses.read(BOAT, AUV)
            ok, why = step_ok(kind, ev)
            rec = {
                "type": kind, "id": cid, "ok": ok, "why": why,
                "wall_s": round(time.time() - t0, 2),
                "sim_s": None if sim_a is None or sim_b is None else round(sim_b - sim_a, 2),
                "auv_xyz_end": xyz_of(auv),
                "event": ev,
            }
            summary["steps"].append(rec)
            print(f"STEP {kind} ok={ok} why={why} sim_s={rec['sim_s']}", flush=True)

            # After detach succeeds, start the boat circle concurrently.
            if kind == "dock" and ok and circle_id is None:
                circle_id, cursor = start_circle(cursor)

            if kind == "hoop":
                verdict_src = os.environ.get(
                    "UDRONE_HOOP_VERDICT", "/tmp/coral_hoop_verdict.json")
                if os.path.isfile(verdict_src):
                    shutil.copy(verdict_src, os.path.join(ep_dir, "hoop_verdict.json"))
                    try:
                        with open(verdict_src, encoding="utf-8") as handle:
                            summary["hoop_verdict"] = json.load(handle)
                    except (OSError, ValueError) as ex:
                        summary["hoop_verdict_error"] = str(ex)
                summary["hoop_sim_s"] = rec["sim_s"]

            if not ok:
                chain = False
                break

        summary["chain_complete"] = chain
        hoop = next((s for s in summary["steps"] if s["type"] == "hoop"), None)
        summary["hoop_pass"] = bool(
            hoop and hoop.get("event") and hoop["event"].get("hoop_pass"))
        rdv = next((s for s in summary["steps"] if s["type"] == "rendezvous"), None)
        summary["latched"] = bool(rdv and rdv.get("ok"))
        if mission_t0 is not None:
            summary["mission_s"] = round(time.time() - mission_t0, 2)
        if args.variant == "hoop":
            summary["result"] = "complete" if chain and summary["hoop_pass"] else (
                "complete_missed" if chain else "incomplete"
            )
            rc = 0 if summary["hoop_pass"] else 1
            return rc
        summary["result"] = "complete" if chain and summary["latched"] else (
            "complete_unlatched" if chain else "incomplete"
        )
        rc = 0 if summary["latched"] else 1
        return rc
    finally:
        # Stop the circle (and any leftover AUV job) when the episode ends.
        abort_all(node, f"{args.prefix}{args.episode:02d}-end")
        cursor = 0
        try:
            cursor = dump_events(event_path, node.events, 0)
        except Exception:
            pass
        summary["ended_wall"] = time.time()
        summary["duration_s"] = round(time.time() - started, 2)
        if mission_t0 is not None and "mission_s" not in summary:
            summary["mission_s"] = round(time.time() - mission_t0, 2)
        summary["state_rows"] = log.rows
        if views is not None:
            try:
                summary["views"] = views.stop()
            except Exception as ex:
                summary["views_error"] = str(ex)
        try:
            summary["runs"] = copy_runs(os.path.join(ep_dir, "runs"), started)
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
        write_json(os.path.join(ep_dir, "summary.json"), summary)
        with open(os.path.join(args.out, "index.jsonl"), "a", encoding="utf-8") as handle:
            handle.write(json.dumps({
                "id": summary.get("id"),
                "episode": args.episode,
                "result": summary.get("result"),
                "chain_complete": summary.get("chain_complete"),
                "hoop_pass": summary.get("hoop_pass"),
                "hoop_sim_s": summary.get("hoop_sim_s"),
                "variant": summary.get("variant"),
                "ic_phase_s": summary.get("ic_phase_s"),
                "latched": summary.get("latched"),
                "mission_s": summary.get("mission_s"),
                "duration_s": summary.get("duration_s"),
                "theta_sha256": summary.get("theta_sha256"),
            }) + "\n")
        print(
            f"EPISODE_DONE {args.episode} {summary.get('result')} "
            f"latched={summary.get('latched')} rows={log.rows}",
            flush=True,
        )
        log.stop()
        poses.stop()
        latch.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main() or 0)
