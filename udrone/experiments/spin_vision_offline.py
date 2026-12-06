#!/usr/bin/env python3
"""Replay one interstellar_docking episode's up-camera frames through spin_vision and
grade the boat estimate against Gazebo.

Needs episode_NN/{states.csv, up_raw/, tags_up.jsonl}. The hull pose given to
the vision code is Gazebo's plus --hull-noise (the controller's own pose
would be used in flight); the tracker starts from Gazebo's boat pose with
--prior-err added, as from boat telemetry.

  python3 spin_vision_offline.py --episode .../episode_07 [--tag-order]
"""
from __future__ import annotations

import argparse
import csv
import itertools
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "behaviours"))
import spin_vision as sv  # noqa: E402


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


class Truth:
    def __init__(self, ep):
        self.rows = [r for r in csv.DictReader(open(os.path.join(ep, "states.csv")))
                     if r["boat_x"] and r["auv_x"]]
        self.t = np.array([float(r["t_sim"]) for r in self.rows])

    def at(self, t):
        i = int(np.clip(np.searchsorted(self.t, t), 1, len(self.t) - 1))
        if t - self.t[i - 1] < self.t[i] - t:
            i -= 1
        r = {k: float(v) for k, v in self.rows[i].items() if k not in ("latch", "phase") and v != ""}
        hull = (np.array([r["auv_x"], r["auv_y"], r["auv_z"]]),
                rpy_matrix(r["auv_roll"], r["auv_pitch"], r["auv_yaw"]))
        boat = (np.array([r["boat_x"], r["boat_y"], r["boat_z"]]), r["boat_yaw"])
        return hull, boat, self.rows[i]["latch"]


def load_tags(ep):
    out = {}
    path = os.path.join(ep, "tags_up.jsonl")
    if os.path.exists(path):
        for line in open(path):
            m = json.loads(line)
            if m["dets"]:
                out[round(m["stamp"], 2)] = [(d["id"], d["corners"]) for d in m["dets"]]
    return out


def tag_order(ep, cam, truth, lag):
    tags = load_tags(ep)
    best = []
    for order in itertools.product((False, True), range(4)):
        errs = []
        for st, dets in tags.items():
            (hp, hR), (bp, by), latch = truth.at(st + lag)
            if latch == "attached":
                continue
            m = sv.measure_tags(dets, cam, hp, hR, order=order)
            if m is None:
                continue
            errs.append((math.hypot(m["x"] - bp[0], m["y"] - bp[1]), abs(sv.wrap_pi(m["psi"] - by))))
        if errs:
            e = np.array(errs)
            best.append((float(np.median(e[:, 1])), order, len(errs), float(np.median(e[:, 0]))))
    for b in sorted(best)[:4]:
        print(f"order={b[1]} n={b[2]} median yaw err={math.degrees(b[0]):.1f} deg "
              f"median pos err={b[3]:.3f} m")
    return sorted(best)[0][1] if best else None


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument("--episode", required=True)
    p.add_argument("--lag", type=float, default=-0.1, help="Gazebo pose time minus frame stamp")
    p.add_argument("--hull-noise", type=float, default=0.0, help="m, added to the hull position")
    p.add_argument("--prior-err", type=float, default=0.4, help="m and 0.3 rad per m of the start error")
    p.add_argument("--tag-order", action="store_true")
    p.add_argument("--out", default="")
    args = p.parse_args(argv)
    ep = args.episode
    cam = sv.UpCamera()
    truth = Truth(ep)
    if args.tag_order:
        order = tag_order(ep, cam, truth, args.lag)
        print("best tag order", order)
        return 0
    import cv2

    frames = sorted(f for f in os.listdir(os.path.join(ep, "up_raw")) if f.endswith(".jpg"))
    tags = load_tags(ep)
    rng = np.random.default_rng(0)
    vb = sv.VisionBoat(cam)
    trk = vb.trk
    rows = []
    hint_bias = (args.prior_err, -args.prior_err, math.radians(15.0))
    for f in frames:
        st = float(f[1:-4])
        (hp, hR), (bp, by), latch = truth.at(st + args.lag)
        if latch == "attached" and rows and rows[-1]["latch"] != "attached":
            break
        hp_n = hp + rng.normal(0.0, args.hull_noise, 3) * np.array([1, 1, 0.3])
        if vb.boat_z is None:
            vb.boat_z = float(bp[2])
        vb.hint(st, bp[0] + hint_bias[0], bp[1] + hint_bias[1], by + hint_bias[2])
        img = cv2.imread(os.path.join(ep, "up_raw", f))
        kind = vb.frame(st, img, hp_n, hR)
        kind += vb.tags(st, tags.get(round(st, 2)), hp_n, hR)
        fit = None
        if not vb.locked(st):
            rows.append({"t": st, "latch": latch, "kind": kind, "pos_err": float("nan"),
                         "yaw_err_deg": float("nan"), "omega_est": float("nan"),
                         "omega_true": 0.0, "sig": None, "fit_n": None, "both": None})
            continue
        x, y, psi, om = trk.state_at(st)
        (hp2, _), (bp2, by2), _l = truth.at(st + args.lag + 0.4)
        omega_true = sv.wrap_pi(by2 - by) / 0.4
        rows.append({
            "t": st, "latch": latch, "kind": kind,
            "pos_err": math.hypot(x - bp[0], y - bp[1]),
            "yaw_err_deg": math.degrees(sv.wrap_pi(psi - by)),
            "omega_est": math.degrees(om), "omega_true": math.degrees(omega_true),
            "sig": trk.sigma(), "fit_n": None if fit is None else fit["n"],
            "both": None if fit is None else fit["both"],
        })
    if not rows:
        print("no frames")
        return 1
    locked = [r for r in rows if not math.isnan(r["pos_err"])]
    sp = [r for r in locked if abs(r["omega_true"]) > 3.0]
    tail = sp
    pe = np.array([r["pos_err"] for r in tail])
    ye = np.array([abs(r["yaw_err_deg"]) for r in tail])
    oe = np.array([abs(r["omega_est"] - r["omega_true"]) for r in tail])
    res = {
        "frames": len(rows), "locked_frames": len(locked), "spinning_locked_frames": len(sp),
        "first_lock_t": locked[0]["t"] if locked else None, "acquired": vb.acquired,
        "pontoon_updates": sum("P" in r["kind"] for r in rows), "pontoon_fits": vb.fits,
        "tag_updates": sum("T" in r["kind"] for r in rows),
        "counts": trk.counts,
        "graded_frames": len(tail),
        "pos_err_m": {"median": round(float(np.median(pe)), 3), "p90": round(float(np.percentile(pe, 90)), 3)},
        "yaw_err_deg": {"median": round(float(np.median(ye)), 2), "p90": round(float(np.percentile(ye, 90)), 2)},
        "omega_err_dps": {"median": round(float(np.median(oe)), 2), "p90": round(float(np.percentile(oe, 90)), 2)},
    }
    print(json.dumps(res, indent=1))
    if args.out:
        with open(args.out, "w") as fh:
            json.dump({"summary": res, "rows": rows}, fh)
    for r in rows[:: max(1, len(rows) // 25)]:
        print(f"t={r['t']:.1f} {r['kind']:2s} pos={r['pos_err']:.2f} yaw={r['yaw_err_deg']:+.1f} "
              f"om={r['omega_est']:+.1f}/{r['omega_true']:+.1f} n={r['fit_n']} both={r['both']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
