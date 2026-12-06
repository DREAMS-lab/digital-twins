#!/usr/bin/env python3
"""Per-run metrics of the close for the with/without dither comparison.

    compare_runs.py LABEL=run.jsonl ... [--json out.json]
"""
import argparse
import json

import numpy as np


def metrics(path):
    rows = [json.loads(line) for line in open(path)]
    close = [r for r in rows if r["stage"] == "close"]
    docked = next(r for r in rows if r["stage"] == "docked")
    t = np.array([r["t"] for r in close])
    rel = np.array([r["truth_rel_p"] for r in close])
    lat = np.hypot(rel[:, 0], rel[:, 1])
    near = np.array([r["d"] < 0.6 for r in close])
    axial = rel[:, 2] - np.array([r["d"] for r in close])
    f = np.array([r["f_chaser"] for r in close])
    rate = np.array([r["rate_err"] for r in close])
    age = np.array([r["fix_age"] for r in close])
    dt = np.diff(t, prepend=t[0])
    return {
        "close_s": round(docked["t"] - t[0], 1),
        "lat_rms_cm": round(100 * float(np.sqrt(np.mean(lat[near] ** 2))), 2),
        "lat_max_cm": round(100 * float(lat[near].max()), 2),
        "axial_lag_cm": round(100 * float(np.mean(axial[near])), 2),
        "rate_rms_dps": round(float(np.sqrt(np.mean(rate ** 2))), 2),
        "blind_max_s": round(float(age.max()), 2),
        "impulse_Ns": round(float(np.sum(np.abs(f).sum(1) * dt)), 2),
        "attach_cm": round(100 * close[-1]["e_truth"], 2),
        "attach_deg": close[-1]["ang_truth_deg"],
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--json")
    a = ap.parse_args()
    out = {}
    for spec in a.runs:
        label, path = spec.split("=", 1)
        out[label] = metrics(path)
    keys = list(next(iter(out.values())))
    print(f"{'':14s}" + "".join(f"{k:>14s}" for k in out))
    for k in keys:
        print(f"{k:14s}" + "".join(f"{out[lab][k]:>14}" for lab in out))
    if a.json:
        with open(a.json, "w") as fh:
            json.dump(out, fh, indent=1)


if __name__ == "__main__":
    main()
