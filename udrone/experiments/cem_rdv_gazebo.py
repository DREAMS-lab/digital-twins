#!/usr/bin/env python3
"""First live Gazebo CEM generation over rendezvous knobs (held boat).

Samples N candidates from a truncated Normal on the four UDRONE_RDV_* knobs,
flies detach → rendezvous for each, ranks by (latched, time), updates μ/σ,
and writes a campaign record. Publishes /coral/learn/* when coral_learn_pub
is importable.

Usage (inside digital-twin-aquatic, ROS_DOMAIN_ID=84):
  python3 -u cem_rdv_gazebo.py --out /root/log/coral_cem_rdv --n 4
"""
from __future__ import annotations

import argparse
import json
import math
import os
import random
import sys
import time
import uuid

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

KEYS = ("chase_mps", "climb_mps", "close_rate", "blend")
BOUNDS = {
    "chase_mps": (0.18, 0.55),
    "climb_mps": (0.06, 0.28),
    "close_rate": (0.06, 0.28),
    "blend": (0.35, 1.0),
}
MU0 = {
    "chase_mps": 0.51,
    "climb_mps": 0.13,
    "close_rate": 0.148,
    "blend": 0.718,
}
SIGMA0 = 0.25  # on the [0,1] scaled box
ALPHA = 0.7
EPS = 0.05
RHO = 0.5
DETACH_S = 45.0
RENDEZVOUS_S = 260.0


def _new_id(prefix):
    return f"{prefix}-{uuid.uuid4().hex[:8]}"


def scale_to_unit(params):
    z = []
    for k in KEYS:
        lo, hi = BOUNDS[k]
        z.append((params[k] - lo) / (hi - lo))
    return z


def unit_to_params(z):
    out = {}
    for k, u in zip(KEYS, z):
        lo, hi = BOUNDS[k]
        out[k] = lo + max(0.0, min(1.0, u)) * (hi - lo)
    return out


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


class Coral(Node):
    def __init__(self):
        super().__init__("coral_cem_rdv")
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


def spin_for(node, seconds):
    end = time.time() + seconds
    while time.time() < end and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)


def wait_idle(node, timeout, want_latch=None):
    end = time.time() + timeout
    while time.time() < end and rclpy.ok():
        spin_for(node, 0.2)
        st = node.status or {}
        if st.get("busy"):
            continue
        latch = st.get("latch")
        if want_latch is None or latch == want_latch:
            return True, st
    return False, node.status


def wait_event(node, cid, terminals, timeout):
    end = time.time() + timeout
    while time.time() < end and rclpy.ok():
        spin_for(node, 0.2)
        for ev in reversed(node.events):
            if ev.get("id") != cid:
                continue
            if ev.get("type") in terminals:
                return ev
    return {"type": "timeout", "id": cid}


def fly_candidate(node, params, idx, out_dir):
    t0 = time.time()
    record = {
        "candidate": idx,
        "params": {k: round(params[k], 4) for k in KEYS},
        "t0": t0,
    }
    ok, st = wait_idle(node, 30.0)
    if not ok:
        record["result"] = "not_idle"
        record["status"] = st
        return record

    # Ensure attached at nest before detach; if free, try rendezvous as recovery later.
    latch = (st or {}).get("latch")
    if latch == "attached":
        did = _new_id(f"c{idx}-dock")
        node.events.clear()
        node.send({"type": "dock", "action": "detach", "id": did})
        ev = wait_event(node, did, {"dock_done", "failed", "rejected", "aborted"}, DETACH_S)
        record["detach"] = ev
        if ev.get("type") != "dock_done":
            record["result"] = "detach_fail"
            record["duration_s"] = round(time.time() - t0, 2)
            return record
        wait_idle(node, 20.0, want_latch="free")
        time.sleep(2.0)

    rid = _new_id(f"c{idx}-rdv")
    node.events.clear()
    cmd = {"type": "rendezvous", "id": rid, **params}
    node.send(cmd)
    ev = wait_event(
        node, rid,
        {"rendezvous_done", "failed", "rejected", "aborted"},
        RENDEZVOUS_S,
    )
    record["rendezvous"] = ev
    spin_for(node, 1.0)
    st = node.status or {}
    latched = st.get("latch") == "attached" or ev.get("type") == "rendezvous_done"
    record["latched"] = bool(latched)
    record["final_latch"] = st.get("latch")
    record["duration_s"] = round(time.time() - t0, 2)
    record["result"] = "latched" if latched else ev.get("type", "fail")
    path = os.path.join(out_dir, f"candidate_{idx:02d}.json")
    with open(path, "w") as f:
        json.dump(record, f, indent=2)
    return record


def rank_key(rec):
    # Better = latched first, then shorter duration.
    latched = 1 if rec.get("latched") else 0
    dur = float(rec.get("duration_s") or 1e9)
    return (-latched, dur)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", default="/root/log/coral_cem_rdv")
    p.add_argument("--n", type=int, default=4, help="candidates this generation")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--generation", type=int, default=0)
    p.add_argument(
        "--from-gen",
        default="",
        help="previous generation_XX.json; use its mu_next/sigma_next as this mean",
    )
    args = p.parse_args()
    os.makedirs(args.out, exist_ok=True)
    rng = random.Random(args.seed)

    mu = scale_to_unit(MU0)
    sigma = [SIGMA0] * len(KEYS)
    if args.from_gen:
        prev = json.load(open(args.from_gen))
        mu = scale_to_unit(prev["mu_next"])
        sigma = [float(s) for s in prev.get("sigma_next", [SIGMA0] * len(KEYS))]
        print(f"from_gen {args.from_gen} mu={prev['mu_next']} sigma={sigma}", flush=True)

    rclpy.init()
    node = Coral()
    learn = None
    LearnState = None
    PHASE_SAMPLE, PHASE_FLY, PHASE_UPDATE = 1, 2, 3
    try:
        sys.path.insert(0, "/root/udrone_boat/behaviours")
        import coral_learn_pub as clp
        LearnState = clp.LearnState
        PHASE_SAMPLE, PHASE_FLY, PHASE_UPDATE = clp.PHASE_SAMPLE, clp.PHASE_FLY, clp.PHASE_UPDATE
        learn = clp.LearnPlotPublisher(node)
    except Exception as e:
        print(f"learn_pub unavailable: {e}", flush=True)

    def pub_learn(**kw):
        if learn is None or LearnState is None:
            return
        # Map 4 rdv knobs into first 4 of the 10-D vector for rqt_plot.
        state = LearnState(
            generation=float(args.generation),
            block="rendezvous",
            active_dims=[0, 1, 2, 3],
            note="cem_rdv_gazebo held-boat",
            **kw,
        )
        learn.publish(state)

    pub_learn(phase=float(PHASE_SAMPLE), mu=mu + [0] * 6, sigma=sigma + [0] * 6)

    records = []
    for i in range(args.n):
        z = sample_trunc_normal(mu, sigma, rng)
        params = unit_to_params(z)
        print(f"candidate {i}: {params}", flush=True)
        pub_learn(
            phase=float(PHASE_FLY),
            episode=float(i + 1),
            candidate=float(i),
            mu=mu + [0] * 6,
            sigma=sigma + [0] * 6,
        )
        rec = fly_candidate(node, params, i, args.out)
        rec["z"] = z
        records.append(rec)
        print(f"  -> {rec['result']} latched={rec.get('latched')} t={rec.get('duration_s')}s", flush=True)

    ordered = sorted(records, key=rank_key)
    n_elite = max(1, int(math.ceil(args.n * RHO)))
    elites = ordered[:n_elite]
    if elites:
        ez = [e["z"] for e in elites]
        mean = [sum(col) / len(col) for col in zip(*ez)]
        if len(ez) > 1:
            var = [
                sum((row[j] - mean[j]) ** 2 for row in ez) / (len(ez) - 1)
                for j in range(len(KEYS))
            ]
        else:
            var = [s * s for s in sigma]
        mu_next = [(1 - ALPHA) * mu[j] + ALPHA * mean[j] for j in range(len(KEYS))]
        sigma_next = [
            math.sqrt(max(EPS * EPS, (1 - ALPHA) * sigma[j] ** 2 + ALPHA * var[j] + EPS * EPS))
            for j in range(len(KEYS))
        ]
    else:
        mu_next, sigma_next = mu, sigma

    report = {
        "method": "cem_rdv_gazebo",
        "plant": "gazebo_held_boat",
        "generation": args.generation,
        "n": args.n,
        "rho": RHO,
        "alpha": ALPHA,
        "eps": EPS,
        "keys": list(KEYS),
        "bounds": BOUNDS,
        "mu0": MU0,
        "mu": unit_to_params(mu),
        "mu_next": unit_to_params(mu_next),
        "sigma": sigma,
        "sigma_next": sigma_next,
        "elite_ids": [e["candidate"] for e in elites],
        "records": records,
        "ordered": [e["candidate"] for e in ordered],
    }
    path = os.path.join(args.out, f"generation_{args.generation:02d}.json")
    with open(path, "w") as f:
        json.dump(report, f, indent=2)
    print(json.dumps({
        "wrote": path,
        "elite": report["elite_ids"],
        "mu_next": report["mu_next"],
        "latched": sum(1 for r in records if r.get("latched")),
    }), flush=True)

    pub_learn(
        phase=float(PHASE_UPDATE),
        episode=float(args.n),
        mu=mu_next + [0] * 6,
        sigma=sigma_next + [0] * 6,
        promotions=0.0,
    )

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
