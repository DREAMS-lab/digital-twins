#!/usr/bin/env python3
"""Offline SDP: the tube the hull keeps around the spin dock's plan.

The controller tracks the plan point p_d with velocity command
v_d + KP (p_d - p) and force m (KV (v_cmd - v) + a_d) (spin_dock_sim's copy of
UdroneHelixController), so the error x = (e, e_dot), e = p - p_d, obeys

    x_dot = A x + B w,   A = [[0, I], [-KV KP I, -KV I]],  B = [[0], [I]],

where w is what the plan's model leaves out (buoyancy, thrust only along the
nose, drag error), as an acceleration. With |w| <= w_max, the smallest
ellipsoid {x : x' P x <= 1} the error can never leave is an LMI
(S-procedure, Q = P^-1, a fixed alpha > 0):

    [[A Q + Q A' + alpha Q, B], [B', -(alpha / w_max^2) I]] <= 0,

minimising the position block of Q (the tube's radius squared) over Q and a
line search on alpha. Solved separately for the horizontal (2 axes, one
norm bound) and the vertical. w_max is a quantile of w measured in flown
episodes' traj.csv (match and close only). Valid while the velocity
correction is unsaturated (KP |e| <= V_CORR_MAX).

    PYTHONPATH=~/work/pylib python3 spin_dock_tube_sdp.py --episodes .../episode_04 .../episode_05
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "behaviours"))
from spin_dock_sim import KP_POS, KV, V_CORR_MAX  # noqa: E402

SMOOTH = 5          # samples (20 Hz) of the moving average before differencing


def load(ep, lead_s):
    """(e, e_dot, w) arrays, n x 3, over match + close of one episode."""
    v = json.load(open(os.path.join(ep, "spin_dock_verdict.json")))
    t1 = v.get("attach_s")
    t0 = (v.get("matched_s") or 0.0) - lead_s
    traj = glob.glob(os.path.join(ep, "runs", "*spin_dock*", "traj.csv"))[0]
    rows, last = [], None
    for r in csv.DictReader(open(traj)):
        if last is None or float(r["path_t"]) > last + 1e-6:
            rows.append(r)
            last = float(r["path_t"])
    t = np.array([float(r["path_t"]) for r in rows])
    p = np.array([[float(r[k]) for k in "xyz"] for r in rows])
    pd = np.array([[float(r[k + "_des"]) for k in "xyz"] for r in rows])
    vv = np.array([[float(r["v" + k]) for k in "xyz"] for r in rows])
    vd = np.array([[float(r["v" + k + "_des"]) for k in "xyz"] for r in rows])
    k = np.ones(SMOOTH) / SMOOTH
    sm = lambda a: np.stack([np.convolve(a[:, i], k, mode="same") for i in range(3)], 1)  # noqa: E731
    e, ed = sm(p - pd), sm(vv - vd)
    edd = np.gradient(ed, t, axis=0)
    w = edd + KV * (ed + KP_POS * e)
    keep = (t >= t0) & (t <= (t1 if t1 is not None else t[-1]))
    keep[:SMOOTH] = keep[-SMOOTH:] = False
    keep &= np.all(np.isfinite(np.hstack([e, ed, w])), 1)
    return e[keep], ed[keep], w[keep]


def system(dim):
    eye = np.eye(dim)
    A = np.block([[np.zeros((dim, dim)), eye], [-KV * KP_POS * eye, -KV * eye]])
    B = np.vstack([np.zeros((dim, dim)), eye])
    return A, B


def tube(dim, w_max, alphas=None):
    """Smallest invariant ellipsoid for |w| <= w_max: (radius_m, P, alpha)."""
    import cvxpy as cp

    A, B = system(dim)
    n = 2 * dim
    best = None
    for a in alphas if alphas is not None else np.geomspace(0.02, 2.0, 40):
        Q = cp.Variable((n, n), symmetric=True)
        lmi = cp.bmat([[A @ Q + Q @ A.T + a * Q, B], [B.T, -(a / w_max ** 2) * np.eye(dim)]])
        cons = [Q >> 1e-9 * np.eye(n), 0.5 * (lmi + lmi.T) << 0]
        prob = cp.Problem(cp.Minimize(cp.trace(Q[:dim, :dim]) / dim), cons)
        try:
            prob.solve(solver=cp.CLARABEL)
        except cp.error.SolverError:
            continue
        if prob.status not in ("optimal", "optimal_inaccurate"):
            continue
        r = math.sqrt(max(np.linalg.eigvalsh(Q.value[:dim, :dim])))
        if best is None or r < best[0]:
            best = (r, np.linalg.inv(Q.value), float(a))
    return best


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--episodes", nargs="+", required=True)
    ap.add_argument("--quantile", type=float, default=0.95)
    ap.add_argument("--lead-s", type=float, default=20.0, help="s of match before 'matched' to include")
    ap.add_argument("--out", default="")
    args = ap.parse_args(argv)
    E, ED, W = [], [], []
    for ep in args.episodes:
        e, ed, w = load(ep, args.lead_s)
        E.append(e)
        ED.append(ed)
        W.append(w)
    e, ed, w = np.concatenate(E), np.concatenate(ED), np.concatenate(W)
    w_h = float(np.quantile(np.hypot(w[:, 0], w[:, 1]), args.quantile))
    w_z = float(np.quantile(np.abs(w[:, 2]), args.quantile))
    res = {"samples": int(len(e)), "quantile": args.quantile, "kp": KP_POS, "kv": KV,
           "w_max_xy": round(w_h, 4), "w_max_z": round(w_z, 4),
           "e_unsaturated_m": round(V_CORR_MAX / KP_POS, 3)}
    for name, dim, wm, cols in (("xy", 2, w_h, [0, 1]), ("z", 1, w_z, [2])):
        r, P, a = tube(dim, wm)
        x = np.hstack([e[:, cols], ed[:, cols]])
        inside = np.einsum("ij,jk,ik->i", x, P, x) <= 1.0
        en = np.linalg.norm(e[:, cols], axis=1)
        res[name] = {"radius_m": round(r, 4), "alpha": round(a, 4), "P": np.round(P, 5).tolist(),
                     "inside_frac": round(float(inside.mean()), 3),
                     "err_m_median": round(float(np.median(en)), 3),
                     "err_m_p95": round(float(np.quantile(en, 0.95)), 3)}
    print(json.dumps(res, indent=1))
    if args.out:
        with open(args.out, "w") as fh:
            json.dump(res, fh, indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
