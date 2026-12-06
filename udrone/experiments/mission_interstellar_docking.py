#!/usr/bin/env python3
"""One interstellar-docking episode, with 10 Hz pose logs.

Mission spec: registry/missions/interstellar_docking.yaml.
  - xudrone lane: detach -> swim clear (aft and down) -> spin_dock.
  - otter_k lane: spin in place, started once the hull is clear of the
    pontoons, held a few seconds after the AUV lane ends so the latched pair
    is seen turning together.

This driver publishes typed /coral/command steps directly (the language door,
dreams_llm_ros2 coral_bridge, runs the same lanes as a fleet plan).

Logs under --out/episode_NN/:
  states.csv, events.jsonl, summary.json, spin_dock_verdict.json, runs/,
  views/{gz,hud,manifest.csv}  (Gazebo viewport + HUD, for synced GIFs)
"""
from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import sys
import time
import uuid

os.environ.setdefault("UDRONE_MISSION", "interstellar_docking")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import rclpy  # noqa: E402

from mission_kiwanis_circle import (  # noqa: E402
    AUV, BOAT, MISSION, SENTENCE, WORLD, Coral, GzPoses, LatchState, StateLog,
    ViewRecorder, abort_all, auv_lane, copy_runs, dump_events, send_and_wait,
    skill_registry, spin_for, wait_ic, write_json, xyz_of, yaw_of,
)

SPIN = MISSION["lanes"]["otter_k"][0]
VERDICT = os.environ.get("UDRONE_SPINDOCK_VERDICT", "/tmp/coral_spin_dock_verdict.json")


def step_ok(kind, ev):
    if ev is None:
        return False, "timeout"
    if ev.get("type") == "rejected":
        return False, ev.get("reason") or "rejected"
    if kind == "dock":
        if ev.get("state") not in (None, "detached"):
            return False, f"latch {ev.get('state')}"
        return True, ""
    if ev.get("failed"):
        return False, str(ev.get("failed"))
    return True, ""


def boat_turns(states_csv, t_from):
    """Unwrapped boat yaw travelled (turns) and peak drift (m) from t_rel >= t_from."""
    import csv
    total = 0.0
    last = None
    start = None
    drift = 0.0
    try:
        with open(states_csv, newline="") as handle:
            for row in csv.DictReader(handle):
                if not row["boat_yaw"] or float(row["t_rel"]) < t_from:
                    continue
                yaw = float(row["boat_yaw"])
                xy = (float(row["boat_x"]), float(row["boat_y"]))
                if last is not None:
                    total += (yaw - last + math.pi) % (2.0 * math.pi) - math.pi
                else:
                    start = xy
                last = yaw
                drift = max(drift, math.hypot(xy[0] - start[0], xy[1] - start[1]))
    except (OSError, ValueError, KeyError):
        return None, None
    return total / (2.0 * math.pi), drift


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument("--episode", type=int, default=0)
    p.add_argument("--out", required=True)
    p.add_argument("--prefix", default="episode")
    p.add_argument("--yaw-rate", type=float, default=float(SPIN["args"]["yaw_rate_dps"]),
                   help="boat spin rate, deg/s")
    p.add_argument("--direction", default=SPIN["args"]["direction"], choices=("ccw", "cw"))
    p.add_argument("--turns", type=float, default=float(SPIN["turns_budget"]),
                   help="spin budget; held when the AUV lane ends")
    p.add_argument("--spin-down-after", type=float,
                   default=float(SPIN.get("spin_down_after_s", 8.0)),
                   help="wall seconds the pair keeps turning after the AUV lane ends")
    p.add_argument("--id", default="")
    p.add_argument("--record-views", dest="record_views", action="store_true", default=None)
    p.add_argument("--no-record-views", dest="record_views", action="store_false")
    p.add_argument("--view-hz", type=float, default=2.0)
    args = p.parse_args(argv)
    if args.record_views is None:
        args.record_views = os.environ.get("UDRONE_RECORD_VIEWS", "1") not in ("0", "false", "no")

    os.makedirs(args.out, exist_ok=True)
    ep_dir = os.path.join(args.out, f"{args.prefix}_{args.episode:02d}")
    os.makedirs(ep_dir, exist_ok=True)

    lane = auv_lane(None)
    spin_after = int((SPIN.get("start_after") or {}).get("steps", 1))
    provenance = skill_registry.provenance(MISSION)
    spin_spec = {"yaw_rate_dps": args.yaw_rate, "direction": args.direction, "turns": args.turns}
    campaign_path = os.path.join(args.out, "campaign.json")
    if not os.path.isfile(campaign_path):
        write_json(campaign_path, {
            "sentence": SENTENCE,
            "plan": {
                "otter_k": [f"spin after {spin_after} xudrone steps, hold "
                            f"{args.spin_down_after:g} s after the xudrone lane ends"],
                "xudrone": [" ".join([skill] + [f"{k}={v}" for k, v in a.items()])
                            for skill, a, _t, _s in lane],
            },
            "registry": provenance, "spin": spin_spec,
            "world": WORLD, "boat_model": BOAT, "auv_model": AUV,
        })

    poses = GzPoses()
    latch = LatchState()
    rclpy.init()
    node = Coral("coral_mission_interstellar")
    spin_for(node, 1.0)
    abort_all(node, f"{args.prefix}{args.episode:02d}-pre")
    spin_for(node, 1.0)

    states_csv = os.path.join(ep_dir, "states.csv")
    log = StateLog(states_csv, poses, latch, lambda: node.status)
    views = None
    if args.record_views and ViewRecorder is not None:
        views = ViewRecorder(os.path.join(ep_dir, "views"), t0=log.t0, hz=args.view_hz)
        views.start()
        print(f"views recording gz_wid={views.gz_wid} hz={args.view_hz}", flush=True)
    elif args.record_views:
        print("views: episode_view_recorder unavailable", flush=True)
    event_path = os.path.join(ep_dir, "events.jsonl")
    started = time.time()
    summary = {
        "id": args.id or f"{args.prefix}-{args.episode:02d}",
        "episode": args.episode, "sentence": SENTENCE, "spin": spin_spec,
        "registry": provenance, "started_wall": started,
    }
    try:
        os.remove(VERDICT)
    except OSError:
        pass
    rc = 1
    spin_id = None
    spin_t_rel = None
    mission_t0 = None
    try:
        ic = wait_ic(node, poses, latch, 180.0)
        summary["ic"] = ic
        print(f"IC {json.dumps(ic)}", flush=True)
        if not ic.get("ok"):
            summary["result"] = "ic_timeout"
            return 2

        cursor = 0
        summary["steps"] = []
        chain = True
        mission_t0 = time.time()
        for n, (kind, step_args, terminal, timeout) in enumerate(lane, start=1):
            cid = f"{args.prefix[0]}{args.episode:02d}-{kind[:4]}-{uuid.uuid4().hex[:6]}"
            cmd = {"type": kind, "id": cid, **step_args}
            if kind == "spin_dock":
                cmd.setdefault("direction", args.direction)
            t0 = time.time()
            _f, sim_a, _p = poses.read(BOAT, AUV)
            ev, side, cursor = send_and_wait(
                node, cmd, terminal, timeout, event_path, cursor,
                also_watch=(spin_id, ("spin_done", "failed")) if spin_id else None,
            )
            _f, sim_b, (boat, auv) = poses.read(BOAT, AUV)
            ok, why = step_ok(kind, ev)
            rec = {
                "type": kind, "id": cid, "ok": ok, "why": why,
                "wall_s": round(time.time() - t0, 2),
                "sim_s": None if sim_a is None or sim_b is None else round(sim_b - sim_a, 2),
                "auv_xyz_end": xyz_of(auv), "boat_xyz_end": xyz_of(boat),
                "event": ev,
            }
            if side is not None:
                rec["spin_event"] = side
            summary["steps"].append(rec)
            print(f"STEP {kind} ok={ok} why={why} sim_s={rec['sim_s']}", flush=True)
            if not ok:
                chain = False
                break
            if n == spin_after and spin_id is None:
                spin_id = f"{args.prefix[0]}{args.episode:02d}-spin-{uuid.uuid4().hex[:6]}"
                scmd = {"type": "spin", "id": spin_id, **spin_spec}
                print(f"SEND {json.dumps(scmd)}", flush=True)
                node.send(scmd)
                spin_for(node, 1.0)
                cursor = dump_events(event_path, node.events, cursor)
                spin_t_rel = time.time() - log.t0
                summary["spin_id"] = spin_id
                summary["steps"].append({
                    "type": "spin", "id": spin_id, "ok": True, "why": "started",
                    "wall_s": 0.0, "event": None,
                })

        if os.path.isfile(VERDICT):
            shutil.copy(VERDICT, os.path.join(ep_dir, "spin_dock_verdict.json"))
            try:
                with open(VERDICT, encoding="utf-8") as handle:
                    summary["spin_dock_verdict"] = json.load(handle)
            except (OSError, ValueError) as ex:
                summary["spin_dock_verdict_error"] = str(ex)
        summary["chain_complete"] = chain
        dock = next((s for s in summary["steps"] if s["type"] == "spin_dock"), None)
        summary["latched"] = bool(dock and dock.get("ok") and latch.state == "attached")
        summary["mission_s"] = round(time.time() - mission_t0, 2)

        # The pair turns together for a few seconds, then the boat is held.
        if spin_id is not None:
            if summary["latched"]:
                t_latch = time.time() - log.t0
                spin_for(node, args.spin_down_after)
                summary["latched_through_spin"] = latch.state == "attached"
                turns, _drift = boat_turns(states_csv, t_latch)
                summary["turns_latched"] = None if turns is None else round(abs(turns), 3)
            hold = {"type": "hold", "id": f"{spin_id}-hold"}
            print(f"SEND {json.dumps(hold)}", flush=True)
            node.send(hold)
            ev = None
            end = time.time() + 8.0
            while time.time() < end and ev is None and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)
                ev = next((e for e in node.events
                           if e.get("id") == spin_id and e.get("type") == "spin_done"), None)
            cursor = dump_events(event_path, node.events, cursor)
            summary["spin_done"] = ev
            print(f"SPIN_DONE {json.dumps(ev)}", flush=True)
        summary["result"] = "complete" if chain and summary["latched"] else (
            "complete_unlatched" if chain else "incomplete")
        rc = 0 if summary["latched"] else 1
        return rc
    finally:
        # After Ctrl-C the ROS context is already down and publish raises;
        # the summary below must still be written.
        try:
            abort_all(node, f"{args.prefix}{args.episode:02d}-end")
        except Exception as ex:
            summary["abort_error"] = str(ex)
        try:
            dump_events(event_path, node.events, 0)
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
        _fresh, sim_t, (boat, auv) = poses.read(BOAT, AUV)
        summary["final"] = {
            "sim_t": sim_t, "latch": latch.state,
            "boat_xyz": xyz_of(boat), "auv_xyz": xyz_of(auv),
            "boat_yaw": yaw_of(boat) if boat is not None else None,
            "status": node.status,
        }
        log.stop()
        if spin_t_rel is not None:
            turns, drift = boat_turns(states_csv, spin_t_rel)
            summary["boat_turns"] = None if turns is None else round(turns, 3)
            summary["boat_drift_m"] = None if drift is None else round(drift, 3)
        write_json(os.path.join(ep_dir, "summary.json"), summary)
        with open(os.path.join(args.out, "index.jsonl"), "a", encoding="utf-8") as handle:
            handle.write(json.dumps({
                "id": summary.get("id"), "episode": args.episode,
                "result": summary.get("result"),
                "chain_complete": summary.get("chain_complete"),
                "latched": summary.get("latched"),
                "boat_turns": summary.get("boat_turns"),
                "mission_s": summary.get("mission_s"),
                "duration_s": summary.get("duration_s"),
            }) + "\n")
        print(
            f"EPISODE_DONE {args.episode} {summary.get('result')} "
            f"latched={summary.get('latched')} rows={log.rows}",
            flush=True,
        )
        poses.stop()
        latch.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main() or 0)
