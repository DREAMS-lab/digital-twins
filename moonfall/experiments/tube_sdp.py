#!/usr/bin/env python3
"""Offline SDP: the tracking tube of the moonfall chaser, and the latch thresholds it implies.

The chaser's PD law (moonfall_dock.pd_wrench) gives, per world axis, for the error
e = p - p* of the true chaser position from the true reference,

    e_ddot = -KP e - KD e_dot + w,

where w is everything that law does not model: PX4's motor-stop dead band, estimate
error fed through the gains, latency, CW forces. With |w| <= w_max, the smallest
ellipsoid {x : x' P x <= 1}, x = (e, e_dot), that the error can never leave is an
LMI (S-procedure, Q = P^-1, fixed alpha > 0, line search on alpha):

    [[A Q + Q A' + alpha Q, B], [B', -(alpha / w_max^2) I]] <= 0,  minimise Q_11.

It is solved for the horizontal pair (one norm bound) and the vertical axis, with
w_max a quantile of w recovered from flown logs (hold, match, close). The tube's
radius sqrt(Q_11) is the tracking band the latch gate must allow, else the weld
waits (camp_vision_m15). The blind coast adds the drift of the coasted estimate,
measured as the growth of |r_est - r_truth| after the last fix. With the latch
envelope E (10 cm) and a safety factor s,

    gate g = r_tube (horizontal and vertical combined),
    blind limit T = (E / s - g - d0) / v_drift,

so a weld on an estimate whose last fix is T old is still inside E / s on truth.

    PYTHONPATH=~/work/pylib python3 tube_sdp.py LOG.jsonl [LOG.jsonl ...] [--json out.json]
"""
from __future__ import annotations

import argparse
import json
import math

import numpy as np

KP, KD = 0.6, 1.4
STAGES = ("hold", "match", "close")
QUANTILE = 0.95
ENVELOPE = 0.10
SAFETY = 2.0
SMOOTH = 5


def load(path):
    with open(path) as f:
        return [json.loads(line) for line in f if line.strip()]


def smooth(x, k=SMOOTH):
    if len(x) < k:
        return x
    ker = np.ones(k) / k
    return np.apply_along_axis(lambda c: np.convolve(c, ker, mode="same"), 0, x)


def segments(rows, stages=STAGES):
    """Contiguous runs of docking-phase rows (hold/match/close), as arrays."""
    seg, out = [], []
    for r in rows:
        if r["stage"] in stages:
            seg.append(r)
        elif seg:
            out.append(seg)
            seg = []
    if seg:
        out.append(seg)
    return [s for s in out if len(s) > 4 * SMOOTH]


def disturbance(rows, stages=STAGES):
    """w per sample (N x 3), from the true error to the true moving reference."""
    ws = []
    for seg in segments(rows, stages):
        t = np.array([r["t"] for r in seg])
        cp = np.array([r["chaser_p"] for r in seg])
        sp = np.array([r["station_p"] for r in seg])
        d = np.array([r["d"] for r in seg])
        e = cp - (sp - np.c_[np.zeros_like(d), np.zeros_like(d), d])
        e = smooth(e)
        de = np.gradient(e, t, axis=0)
        dde = np.gradient(smooth(de), t, axis=0)
        w = dde + KD * de + KP * e
        cut = 2 * SMOOTH
        ws.append(w[cut:-cut])
    return np.vstack(ws) if ws else np.zeros((0, 3))


def blind_drift(rows):
    """(d0, rate) per blind interval: estimate error at the last fix and its growth rate."""
    out, start = [], None
    for r in rows:
        if r["stage"] not in ("close", "latch") or r.get("r_est") is None:
            start = None
            continue
        err = float(np.linalg.norm(np.array(r["r_est"]) - np.array(r["r_truth"])))
        age = r.get("fix_age")
        if age is not None and age > 0.3:
            if start is None:
                start = (r["t"] - age, err)
            elif r["t"] - start[0] > 1.0:
                out.append((start[1], (err - start[1]) / (r["t"] - start[0]), r["t"] - start[0]))
        else:
            start = None
    return out


def tube(w_max, dims):
    import cvxpy as cp
    A = np.block([[np.zeros((dims, dims)), np.eye(dims)], [-KP * np.eye(dims), -KD * np.eye(dims)]])
    B = np.vstack([np.zeros((dims, dims)), np.eye(dims)])
    best = (math.inf, None, None)
    for alpha in np.geomspace(0.02, 2 * KD, 40):
        Q = cp.Variable((2 * dims, 2 * dims), symmetric=True)
        lmi = cp.bmat([[A @ Q + Q @ A.T + alpha * Q, B], [B.T, -(alpha / w_max ** 2) * np.eye(dims)]])
        prob = cp.Problem(cp.Minimize(cp.trace(Q[:dims, :dims]) / dims), [Q >> 1e-9 * np.eye(2 * dims), lmi << 0])
        try:
            prob.solve(solver=cp.CLARABEL)
        except cp.SolverError:
            continue
        if prob.status == "optimal" and prob.value < best[0]:
            best = (prob.value, alpha, Q.value)
    val, alpha, Q = best
    return math.sqrt(val), alpha, Q


def analyse(paths, stages=STAGES):
    rows_by = {p: load(p) for p in paths}
    w = np.vstack([disturbance(r, stages) for r in rows_by.values()])
    w_h = float(np.quantile(np.linalg.norm(w[:, :2], axis=1), QUANTILE))
    w_z = float(np.quantile(np.abs(w[:, 2]), QUANTILE))
    r_h, a_h, _ = tube(w_h, 2)
    r_z, a_z, _ = tube(w_z, 1)
    drift = [x for r in rows_by.values() for x in blind_drift(r)]
    d0 = float(np.median([x[0] for x in drift])) if drift else 0.0
    v = float(np.quantile([max(x[1], 0.0) for x in drift], 0.9)) if drift else 0.0
    gate = math.hypot(r_h, r_z)
    t_blind = (ENVELOPE / SAFETY - gate - d0) / v if v > 0 else math.inf
    return {"samples": int(len(w)), "w_h_m_s2": w_h, "w_z_m_s2": w_z,
            "tube_h_m": r_h, "tube_z_m": r_z, "alpha_h": a_h, "alpha_z": a_z,
            "static_band_h_m": w_h / KP, "static_band_z_m": w_z / KP,
            "blind_intervals": len(drift), "blind_d0_m": d0, "blind_drift_m_s": v,
            "gate_m": gate, "blind_limit_s": t_blind}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("logs", nargs="+")
    ap.add_argument("--json")
    ap.add_argument("--stages", default="hold,match,close")
    a = ap.parse_args()
    res = analyse(a.logs, tuple(a.stages.split(",")))
    for k, v in res.items():
        print(f"{k:18s} {v:.4f}" if isinstance(v, float) else f"{k:18s} {v}")
    if a.json:
        with open(a.json, "w") as f:
            json.dump(res, f, indent=1)


if __name__ == "__main__":
    main()
