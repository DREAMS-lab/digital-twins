#!/usr/bin/env python3
"""Sample one CEM generation's θ candidates (no flying).

Writes plan.json with N candidates (z, params) and dumps each to
candidate_XX_theta.json. Host restart loop then flies each.
"""
from __future__ import annotations

import argparse
import json
import os
import random
import sys

BEH = os.environ.get("UDRONE_BEHAVIOURS", "/root/udrone_boat/behaviours")
sys.path.insert(0, BEH)
import skill_registry  # noqa: E402
import theta as th  # noqa: E402

MISSION = skill_registry.load_mission(os.environ.get("UDRONE_MISSION", "kiwanis_full"))
SIGMA0 = float(MISSION["cem"]["sigma0"])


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


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", required=True)
    p.add_argument("--n", type=int, default=int(MISSION["cem"]["n_candidates"]))
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--generation", type=int, default=0)
    p.add_argument("--block", default="rendezvous")
    p.add_argument("--from-gen", default="")
    p.add_argument("--incumbent", default="")
    p.add_argument("--short", action="store_true")
    p.add_argument("--variant", default="",
                   help="episode variant (default: the mission's cem.blocks[block].variant)")
    p.add_argument("--n-ic", type=int, default=-1,
                   help="initial conditions per candidate (default: mission ic.n, else 1)")
    p.add_argument("--diameter", type=float, default=20.0)
    p.add_argument("--speed", type=float, default=0.5)
    p.add_argument("--direction", default="ccw")
    args = p.parse_args()
    os.makedirs(args.out, exist_ok=True)
    rng = random.Random(args.seed)

    block_spec = ((MISSION["cem"].get("blocks") or {}).get(args.block) or {})
    variant = "short" if args.short else (args.variant or block_spec.get("variant") or "full")
    ic_name = block_spec.get("ic")
    ics = [{"phase_s": 0.0}]
    if ic_name == "circle_phase":
        spec = MISSION["ic"]["circle_phase"]
        n_ic = args.n_ic if args.n_ic >= 0 else int(spec.get("n", 1))
        lo, hi = (float(v) for v in spec["lap_frac"])
        # Its own stream: the same seed gives the same starts whatever n is.
        ic_rng = random.Random(f"ic-{args.seed}-{args.generation}")
        fracs = sorted(ic_rng.uniform(lo, hi) for _ in range(max(1, n_ic)))
        ics = [{"lap_frac": round(f, 4), "phase_s": round(skill_registry.circle_phase_s(MISSION, f), 2)}
               for f in fracs]
    with open(os.path.join(args.out, f"ics_gen{args.generation:02d}.txt"), "w", encoding="utf-8") as f:
        for ic in ics:
            f.write(f"{ic['phase_s']}\n")

    keys = list(th.KEYS) if args.block == "all" else list(th.block_keys(args.block))
    # Not the live theta.json: it may still hold the last candidate flown.
    if args.incumbent and os.path.isfile(args.incumbent):
        base = th.load(args.incumbent)
    else:
        base = th.clamp(skill_registry.load_incumbent()["theta"])

    mu = th.scale_to_unit(base, keys)
    sigma = [SIGMA0] * len(keys)
    if args.from_gen:
        prev = json.load(open(args.from_gen, encoding="utf-8"))
        mu = th.scale_to_unit(prev["mu_next"], keys)
        sigma = [float(s) for s in prev.get("sigma_next", sigma)]
        if len(sigma) != len(keys):
            sigma = [SIGMA0] * len(keys)

    cands = []
    for i in range(args.n):
        z = sample_trunc_normal(mu, sigma, rng)
        params = th.unit_to_params(z, keys, base=base)
        path = os.path.join(args.out, f"candidate_{i:02d}_theta.json")
        th.dump(params, path)
        cands.append({
            "candidate": i,
            "z": z,
            "params": params,
            "theta_path": path,
            "theta_sha256": th.sha256(params),
        })
        print(f"cand {i}: {[round(params[k], 4) for k in keys]}", flush=True)

    plan = {
        "generation": args.generation,
        "block": args.block,
        "keys": keys,
        "n": args.n,
        "seed": args.seed,
        "short": variant == "short",
        "variant": variant,
        "ic": ic_name,
        "ics": ics,
        "circle": {
            "diameter_m": args.diameter,
            "speed_mps": args.speed,
            "direction": args.direction,
        },
        "mu": th.unit_to_params(mu, keys, base=base),
        "sigma": sigma,
        "base": base,
        "registry": skill_registry.provenance(MISSION),
        "candidates": cands,
    }
    out = os.path.join(args.out, f"plan_gen{args.generation:02d}.json")
    with open(out, "w", encoding="utf-8") as f:
        json.dump(plan, f, indent=2)
        f.write("\n")
    print(json.dumps({"wrote": out, "n": args.n, "variant": variant, "ics": ics}), flush=True)


if __name__ == "__main__":
    main()
