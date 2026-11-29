#!/usr/bin/env python3
"""Paired promotion test: challenger vs incumbent (paper §loop, m=20, α=0.05).

Each block flies both systems once at the same circle condition, random order.
A win is when the challenger's episode outranks the incumbent's. Promote when
Pr[Bin(m,1/2) >= W] <= alpha (default: W >= 15 for m=20 → p≈0.021).
"""
from __future__ import annotations

import argparse
import json
import os
import random
import shutil
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
BEH = os.environ.get("UDRONE_BEHAVIOURS", "/root/udrone_boat/behaviours")
sys.path.insert(0, BEH)
sys.path.insert(0, HERE)

import skill_registry  # noqa: E402
import theta as th  # noqa: E402
from episode_rank import better, sign_test_p  # noqa: E402

MISSION = skill_registry.load_mission(os.environ.get("UDRONE_MISSION", "kiwanis_full"))

THETA_PATH = os.environ.get("UDRONE_THETA_FILE", os.path.join(BEH, "theta.json"))


def write_json(path, obj):
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(obj, f, indent=2)
        f.write("\n")


def fly(out_dir, block, side, theta_path, diameter, speed, direction, short):
    dest = os.path.join(out_dir, f"block_{block:02d}", side)
    os.makedirs(dest, exist_ok=True)
    # Point the live θ file at this side's constants for the skill spawn.
    shutil.copy(theta_path, THETA_PATH)
    cmd = [
        sys.executable, "-u",
        os.path.join(HERE, "mission_kiwanis_circle.py"),
        "--episode", "0",
        "--out", dest,
        "--prefix", "episode",
        "--diameter", str(diameter),
        "--speed", str(speed),
        "--direction", direction,
        "--skip-ic-match",
        "--id", f"b{block:02d}-{side}",
    ]
    if short:
        cmd.append("--short")
    env = {**os.environ, "UDRONE_THETA_FILE": THETA_PATH}
    print(f"FLY {side} {' '.join(cmd)}", flush=True)
    subprocess.run(cmd, env=env)
    summary_path = os.path.join(dest, "episode_00", "summary.json")
    if not os.path.isfile(summary_path):
        return {"id": f"b{block}-{side}", "result": "no_summary", "latched": False}
    with open(summary_path, encoding="utf-8") as f:
        return json.load(f)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", default="/root/log/coral_promote")
    p.add_argument("--incumbent", default="",
                   help="θ json for incumbent (default: registry incumbent)")
    p.add_argument("--challenger", required=True, help="θ json for challenger")
    p.add_argument("--m", type=int, default=int(MISSION["promotion"]["m"]))
    p.add_argument("--alpha", type=float, default=float(MISSION["promotion"]["alpha"]))
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--diameter", type=float, default=20.0)
    p.add_argument("--speed", type=float, default=0.5)
    p.add_argument("--direction", default="ccw")
    p.add_argument("--short", action="store_true",
                   help="use short episodes (debug only; lock uses full)")
    p.add_argument("--install-on-promote", action="store_true",
                   help="record a new registry incumbent version and install it if promoted")
    args = p.parse_args()
    os.makedirs(args.out, exist_ok=True)
    rng = random.Random(args.seed)

    if not args.incumbent:
        args.incumbent = os.path.join(args.out, "incumbent_registry.json")
        skill_registry.install_incumbent(args.incumbent)
    inc = th.load(args.incumbent)
    chal = th.load(args.challenger)
    # Stash copies inside the campaign.
    th.dump(inc, os.path.join(args.out, "incumbent.json"))
    th.dump(chal, os.path.join(args.out, "challenger.json"))

    blocks = []
    wins = 0
    for b in range(args.m):
        order = ["challenger", "incumbent"]
        rng.shuffle(order)
        results = {}
        for side in order:
            path = args.challenger if side == "challenger" else args.incumbent
            # Outer loop should restart the sim between sides; we still fly.
            results[side] = fly(
                args.out, b, side, path,
                args.diameter, args.speed, args.direction, args.short,
            )
            time.sleep(1.0)
        win = better(results["challenger"], results["incumbent"])
        if win:
            wins += 1
        block = {
            "block": b,
            "order": order,
            "win": win,
            "challenger": {
                "result": results["challenger"].get("result"),
                "latched": results["challenger"].get("latched"),
                "mission_s": results["challenger"].get("mission_s"),
            },
            "incumbent": {
                "result": results["incumbent"].get("result"),
                "latched": results["incumbent"].get("latched"),
                "mission_s": results["incumbent"].get("mission_s"),
            },
        }
        blocks.append(block)
        write_json(os.path.join(args.out, f"block_{b:02d}.json"), block)
        print(f"block {b}: win={win} W={wins}/{b+1}", flush=True)

    p_null = sign_test_p(wins, args.m)
    promote = p_null <= args.alpha
    report = {
        "method": "paired_promotion",
        "m": args.m,
        "alpha": args.alpha,
        "wins": wins,
        "p_null": p_null,
        "promote": promote,
        "incumbent_sha": th.sha256(inc),
        "challenger_sha": th.sha256(chal),
        "circle": {
            "diameter_m": args.diameter,
            "speed_mps": args.speed,
            "direction": args.direction,
        },
        "short": bool(args.short),
        "registry": skill_registry.provenance(MISSION),
        "blocks": blocks,
    }
    report_path = os.path.join(args.out, "promotion.json")
    write_json(report_path, report)
    if promote and args.install_on_promote:
        entry = skill_registry.promote(chal, dict(report, path=report_path),
                                       note=f"challenger {args.challenger}")
        skill_registry.install_incumbent(THETA_PATH)
        report["installed"] = THETA_PATH
        report["incumbent_version"] = entry["version"]
        write_json(report_path, report)
        print(f"PROMOTED → registry incumbent v{entry['version']}, installed {THETA_PATH}; "
              f"copy registry/incumbent back to the repo", flush=True)
    else:
        # Restore incumbent on the live path.
        th.dump(inc, THETA_PATH)
        print(
            f"PROMOTE={promote} W={wins}/{args.m} p={p_null:.4f} "
            f"(need p<={args.alpha})",
            flush=True,
        )
    print(json.dumps({
        "promote": promote, "wins": wins, "m": args.m, "p_null": p_null,
    }, indent=2), flush=True)
    sys.exit(0 if promote else 1)


if __name__ == "__main__":
    main()
