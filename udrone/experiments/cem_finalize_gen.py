#!/usr/bin/env python3
"""Finalize a CEM generation from plan.json + flown candidate summaries."""
from __future__ import annotations

import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
BEH = os.environ.get("UDRONE_BEHAVIOURS", "/root/udrone_boat/behaviours")
sys.path.insert(0, BEH)
sys.path.insert(0, HERE)

import skill_registry  # noqa: E402
import theta as th  # noqa: E402
from episode_rank import key_for, paired_mean_rank  # noqa: E402

MISSION = skill_registry.load_mission(os.environ.get("UDRONE_MISSION", "kiwanis_full"))
ALPHA = float(MISSION["cem"]["alpha"])
EPS = float(MISSION["cem"]["eps"])
RHO = float(MISSION["cem"]["rho"])
THETA_PATH = os.environ.get("UDRONE_THETA_FILE", os.path.join(BEH, "theta.json"))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", required=True)
    p.add_argument("--generation", type=int, default=0)
    args = p.parse_args()

    plan_path = os.path.join(args.out, f"plan_gen{args.generation:02d}.json")
    plan = json.load(open(plan_path, encoding="utf-8"))
    planned = (plan.get("registry") or {}).get("theta_space_sha256")
    current = skill_registry.theta_space_sha256()
    if planned and planned != current:
        sys.exit(f"theta bounds changed since {plan_path} was sampled "
                 f"({planned[:12]} -> {current[:12]}); not finalizing")
    keys = plan["keys"]
    base = plan["base"]
    mu = th.scale_to_unit(plan["mu"], keys)
    sigma = [float(s) for s in plan["sigma"]]

    ics = plan.get("ics") or [{"phase_s": 0.0}]
    records = []
    for c in plan["candidates"]:
        i = int(c["candidate"])
        cdir = os.path.join(args.out, f"candidate_{i:02d}")
        eps = []
        if len(ics) > 1 or os.path.isdir(os.path.join(cdir, "ic_00")):
            # Paired layout: candidate_XX/ic_YY/summary.json, one per plan["ics"].
            for j in range(len(ics)):
                path = os.path.join(cdir, f"ic_{j:02d}", "summary.json")
                eps.append(json.load(open(path, encoding="utf-8")) if os.path.isfile(path)
                           else {"id": f"cand-{i}-ic-{j}", "result": "no_summary",
                                 "variant": plan.get("variant"), "latched": False})
        else:
            path = os.path.join(cdir, "summary.json")
            eps.append(json.load(open(path, encoding="utf-8")) if os.path.isfile(path)
                       else {"id": f"cand-{i}", "result": "no_summary", "latched": False})
        keys_ep = [list(key_for(s)) for s in eps]
        rec = {
            "candidate": i,
            "params": {k: round(float(c["params"][k]), 4) for k in th.KEYS},
            "block_params": {k: round(float(c["params"][k]), 4) for k in keys},
            "z": c["z"],
            "theta_sha256": c.get("theta_sha256"),
            "episodes": eps,
            "latched_any": any(bool(s.get("latched")) for s in eps),
            "hoop_passes": sum(1 for s in eps if s.get("hoop_pass")),
            "mean_mission_s": sum(float(s.get("mission_s") or 0) for s in eps) / len(eps),
            "rank_key": max(keys_ep),
            "rank_keys": keys_ep,
        }
        records.append(rec)
        with open(os.path.join(args.out, f"candidate_{i:02d}.json"), "w", encoding="utf-8") as f:
            json.dump(rec, f, indent=2)
            f.write("\n")

    for rec, mr in zip(records, paired_mean_rank([r["episodes"] for r in records])):
        rec["mean_rank"] = mr

    ordered = sorted(records, key=lambda r: (r["mean_rank"], r["rank_key"]))
    n_elite = max(1, int(math.ceil(len(records) * RHO)))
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
    challenger_path = os.path.join(args.out, f"challenger_gen{args.generation:02d}.json")
    th.dump(mu_next_params, challenger_path)
    skill_registry.install_incumbent(THETA_PATH)

    report = {
        "method": "cem_full_mission",
        "plant": "gazebo_kiwanis_circle",
        "generation": args.generation,
        "block": plan["block"],
        "keys": keys,
        "n": len(records),
        "rho": RHO,
        "alpha": ALPHA,
        "eps": EPS,
        "short": plan.get("short"),
        "variant": plan.get("variant"),
        "ics": ics,
        "circle": plan.get("circle"),
        "mu": {k: round(mu_params[k], 4) for k in keys},
        "mu_next": {k: round(mu_next_params[k], 4) for k in keys},
        "mu_full": {k: round(mu_next_params[k], 4) for k in th.KEYS},
        "sigma": sigma,
        "sigma_next": sigma_next,
        "elite_ids": [e["candidate"] for e in elites],
        "ordered": [e["candidate"] for e in ordered],
        "records": [
            {
                k: v for k, v in r.items() if k != "episodes"
            } | {
                "episode_results": [
                    {
                        "id": s.get("id"),
                        "result": s.get("result"),
                        "latched": s.get("latched"),
                        "mission_s": s.get("mission_s"),
                        "hoop_pass": s.get("hoop_pass"),
                        "hoop_sim_s": s.get("hoop_sim_s"),
                        "ic_phase_s": s.get("ic_phase_s"),
                    }
                    for s in r["episodes"]
                ],
            }
            for r in records
        ],
        "challenger_path": challenger_path,
        "incumbent_restored": THETA_PATH,
        "registry": skill_registry.provenance(MISSION),
        "plan_registry": plan.get("registry"),
    }
    path = os.path.join(args.out, f"generation_{args.generation:02d}.json")
    with open(path, "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2)
        f.write("\n")
    print(json.dumps({
        "wrote": path,
        "elite": report["elite_ids"],
        "mu_next": report["mu_next"],
        "latched": sum(1 for r in records if r.get("latched_any")),
        "challenger": challenger_path,
    }, indent=2), flush=True)


if __name__ == "__main__":
    main()
