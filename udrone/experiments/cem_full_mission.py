#!/usr/bin/env python3
"""Full-paper CEM generation over one θ block on the concurrent mission.

Samples N candidates from a truncated Normal on a skill block (default
rendezvous), writes θ, flies each candidate (short or full episode), ranks by
paper §order, updates μ/σ, and optionally publishes /coral/learn/*.

Usage (inside digital-twin-aquatic, ROS_DOMAIN_ID=84):
  python3 -u cem_full_mission.py --out /root/log/coral_cem_full --n 4 --short
  python3 -u cem_full_mission.py --out /root/log/coral_cem_full --from-gen ... --generation 1
"""
from __future__ import annotations

import argparse
import json
import math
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

import theta as th  # noqa: E402
from episode_rank import mean_rank, rank_key  # noqa: E402

ALPHA = 0.7
EPS = 0.05
RHO = 0.5
SIGMA0 = 0.25
THETA_PATH = os.environ.get("UDRONE_THETA_FILE", os.path.join(BEH, "theta.json"))


def sample_trunc_normal(mu, sigma, rng):
    z = []
    for m, s in zip(mu, sigma):
        for _ in range(40):
            v = rng.gauss(m, s)
            if 0.0 <= v <= 1.0:
                break
        else:
            v = max(0.0, min(1.0, v))
        z.append(v)
    return z


def write_json(path, obj):
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(obj, f, indent=2)
        f.write("\n")


def fly_episode(out_dir, idx, short, diameter, speed, direction, seed_extra=""):
    """Run one mission_kiwanis_circle episode; return summary dict."""
    ep_out = out_dir
    cmd = [
        sys.executable, "-u",
        os.path.join(HERE, "mission_kiwanis_circle.py"),
        "--episode", str(idx),
        "--out", ep_out,
        "--prefix", "candidate",
        "--diameter", str(diameter),
        "--speed", str(speed),
        "--direction", direction,
        "--skip-ic-match",
        "--id", f"cand-{idx}{seed_extra}",
    ]
    if short:
        cmd.append("--short")
    print(f"FLY {' '.join(cmd)}", flush=True)
    env = {**os.environ, "UDRONE_THETA_FILE": THETA_PATH}
    # Host may restart sim between candidates; caller handles that.
    proc = subprocess.run(cmd, env=env)
    summary_path = os.path.join(ep_out, f"candidate_{idx:02d}", "summary.json")
    if not os.path.isfile(summary_path):
        return {
            "id": f"cand-{idx}",
            "episode": idx,
            "result": "no_summary",
            "latched": False,
            "rc": proc.returncode,
        }
    with open(summary_path, encoding="utf-8") as f:
        summary = json.load(f)
    summary["rc"] = proc.returncode
    return summary


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", default="/root/log/coral_cem_full")
    p.add_argument("--n", type=int, default=4)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--generation", type=int, default=0)
    p.add_argument("--block", default="rendezvous",
                   choices=sorted(th.BLOCKS.keys()) + ["all"])
    p.add_argument("--from-gen", default="",
                   help="previous generation_XX.json for μ/σ warm-start")
    p.add_argument("--incumbent", default="",
                   help="θ json path for non-sampled dims (default: NOW or file)")
    p.add_argument("--short", action="store_true",
                   help="short CEM episode: detach+circle∥rdv")
    p.add_argument("--diameter", type=float, default=20.0)
    p.add_argument("--speed", type=float, default=0.5)
    p.add_argument("--direction", default="ccw")
    p.add_argument("--episodes-per-cand", type=int, default=1)
    args = p.parse_args()
    os.makedirs(args.out, exist_ok=True)
    rng = random.Random(args.seed)

    keys = list(th.KEYS) if args.block == "all" else list(th.block_keys(args.block))
    if args.incumbent and os.path.isfile(args.incumbent):
        base = th.load(args.incumbent)
    elif os.path.isfile(THETA_PATH):
        base = th.load(THETA_PATH)
    else:
        base = dict(th.NOW)

    mu = th.scale_to_unit(base, keys)
    sigma = [SIGMA0] * len(keys)
    if args.from_gen:
        prev = json.load(open(args.from_gen, encoding="utf-8"))
        mu = th.scale_to_unit(prev["mu_next"], keys)
        sigma = [float(s) for s in prev.get("sigma_next", [SIGMA0] * len(keys))]
        if len(sigma) != len(keys):
            sigma = [SIGMA0] * len(keys)
        print(f"from_gen {args.from_gen} mu={prev['mu_next']}", flush=True)

    # Optional learn publisher (best-effort).
    learn = None
    LearnState = None
    PHASE_SAMPLE = PHASE_FLY = PHASE_UPDATE = 1, 2, 3
    node = None
    try:
        import rclpy
        from coral_learn_pub import LearnPlotPublisher, LearnState as LS
        from coral_learn_pub import PHASE_SAMPLE as PS, PHASE_FLY as PF, PHASE_UPDATE as PU
        LearnState, PHASE_SAMPLE, PHASE_FLY, PHASE_UPDATE = LS, PS, PF, PU
        rclpy.init()
        from rclpy.node import Node
        node = Node("coral_cem_full")
        learn = LearnPlotPublisher(node)
    except Exception as e:
        print(f"learn_pub unavailable: {e}", flush=True)

    active = [th.KEYS.index(k) for k in keys]

    def pack_mu_sig(mu_u, sig_u):
        full_mu = th.scale_to_unit(base)
        full_sig = [0.0] * len(th.KEYS)
        for i, k in enumerate(keys):
            full_mu[th.KEYS.index(k)] = mu_u[i]
            full_sig[th.KEYS.index(k)] = sig_u[i]
        return full_mu, full_sig

    def pub_learn(phase, episode=0.0, candidate=0.0, mu_u=None, sig_u=None, promotions=0.0):
        if learn is None or LearnState is None:
            return
        full_mu, full_sig = pack_mu_sig(mu_u or mu, sig_u or sigma)
        state = LearnState(
            generation=float(args.generation),
            block=args.block,
            active_dims=active,
            note=f"cem_full {'short' if args.short else 'full'}",
            phase=float(phase),
            episode=float(episode),
            candidate=float(candidate),
            mu=full_mu,
            sigma=full_sig,
            promotions=float(promotions),
        )
        learn.publish(state)
        if node is not None:
            import rclpy as _r
            _r.spin_once(node, timeout_sec=0.05)

    pub_learn(PHASE_SAMPLE)

    records = []
    summaries_pool = []
    for i in range(args.n):
        z = sample_trunc_normal(mu, sigma, rng)
        cand = th.unit_to_params(z, keys, base=base)
        th.dump(cand, THETA_PATH)
        print(f"candidate {i}: {[round(cand[k], 4) for k in keys]}", flush=True)
        pub_learn(PHASE_FLY, episode=float(i + 1), candidate=float(i))

        ep_summaries = []
        for e in range(args.episodes_per_cand):
            # Caller / outer script may simctl-restart between episodes.
            s = fly_episode(
                args.out, i if args.episodes_per_cand == 1 else i * 10 + e,
                args.short, args.diameter, args.speed, args.direction,
                seed_extra=f"-e{e}",
            )
            ep_summaries.append(s)
            summaries_pool.append(s)
            print(
                f"  ep{e} -> {s.get('result')} latched={s.get('latched')} "
                f"t={s.get('mission_s')}",
                flush=True,
            )

        rec = {
            "candidate": i,
            "params": {k: round(cand[k], 4) for k in th.KEYS},
            "block_params": {k: round(cand[k], 4) for k in keys},
            "z": z,
            "theta_sha256": th.sha256(cand),
            "episodes": ep_summaries,
            "latched_any": any(s.get("latched") for s in ep_summaries),
            "mean_mission_s": (
                sum(float(s.get("mission_s") or 0) for s in ep_summaries)
                / max(1, len(ep_summaries))
            ),
        }
        # Provisional rank key from first / mean episode.
        primary = ep_summaries[0]
        rec["rank_key"] = list(rank_key(primary))
        records.append(rec)
        write_json(os.path.join(args.out, f"candidate_{i:02d}.json"), rec)

    # Rank candidates by mean rank over their episodes in the pooled set.
    for rec in records:
        rec["mean_rank"] = mean_rank(rec["episodes"], summaries_pool)

    ordered = sorted(records, key=lambda r: (r["mean_rank"], r["rank_key"]))
    n_elite = max(1, int(math.ceil(args.n * RHO)))
    elites = ordered[:n_elite]
    if elites:
        ez = [e["z"] for e in elites]
        mean = [sum(col) / len(col) for col in zip(*ez)]
        if len(ez) > 1:
            var = [
                sum((row[j] - mean[j]) ** 2 for row in ez) / (len(ez) - 1)
                for j in range(len(keys))
            ]
        else:
            var = [s * s for s in sigma]
        mu_next = [(1 - ALPHA) * mu[j] + ALPHA * mean[j] for j in range(len(keys))]
        sigma_next = [
            math.sqrt(max(EPS * EPS, (1 - ALPHA) * sigma[j] ** 2 + ALPHA * var[j] + EPS * EPS))
            for j in range(len(keys))
        ]
    else:
        mu_next, sigma_next = mu, sigma

    mu_params = th.unit_to_params(mu, keys, base=base)
    mu_next_params = th.unit_to_params(mu_next, keys, base=base)
    # Persist challenger mean as next θ suggestion (incumbent unchanged until promotion).
    challenger_path = os.path.join(args.out, f"challenger_gen{args.generation:02d}.json")
    th.dump(mu_next_params, challenger_path)

    report = {
        "method": "cem_full_mission",
        "plant": "gazebo_kiwanis_circle",
        "generation": args.generation,
        "block": args.block,
        "keys": keys,
        "n": args.n,
        "rho": RHO,
        "alpha": ALPHA,
        "eps": EPS,
        "short": bool(args.short),
        "circle": {
            "diameter_m": args.diameter,
            "speed_mps": args.speed,
            "direction": args.direction,
        },
        "mu": {k: round(mu_params[k], 4) for k in keys},
        "mu_next": {k: round(mu_next_params[k], 4) for k in keys},
        "mu_full": {k: round(mu_next_params[k], 4) for k in th.KEYS},
        "sigma": sigma,
        "sigma_next": sigma_next,
        "elite_ids": [e["candidate"] for e in elites],
        "ordered": [e["candidate"] for e in ordered],
        "records": [
            {k: v for k, v in r.items() if k != "episodes"} | {
                "episode_results": [
                    {
                        "id": s.get("id"),
                        "result": s.get("result"),
                        "latched": s.get("latched"),
                        "mission_s": s.get("mission_s"),
                    }
                    for s in r["episodes"]
                ],
            }
            for r in records
        ],
        "challenger_path": challenger_path,
        "incumbent_path": args.incumbent or THETA_PATH,
    }
    path = os.path.join(args.out, f"generation_{args.generation:02d}.json")
    write_json(path, report)
    print(json.dumps({
        "wrote": path,
        "elite": report["elite_ids"],
        "mu_next": report["mu_next"],
        "latched": sum(1 for r in records if r.get("latched_any")),
        "challenger": challenger_path,
    }, indent=2), flush=True)

    pub_learn(PHASE_UPDATE, episode=float(args.n), mu_u=mu_next, sig_u=sigma_next)

    # Leave incumbent θ in place (challenger is separate until promotion).
    th.dump(base, THETA_PATH)

    if node is not None:
        node.destroy_node()
        import rclpy as _r
        _r.shutdown()


if __name__ == "__main__":
    main()
