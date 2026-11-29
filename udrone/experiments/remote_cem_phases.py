#!/usr/bin/env python3
"""Time spent per rendezvous phase (sim seconds) in CEM short eps and pilot rdv segments."""
import csv
from collections import OrderedDict
from pathlib import Path


def phase_times(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    acc = OrderedDict()
    for a, b in zip(rows, rows[1:]):
        try:
            dt = float(b["t_sim"]) - float(a["t_sim"])
        except (ValueError, KeyError):
            continue
        if dt < 0 or dt > 2:
            continue
        ph = a.get("phase") or "?"
        acc[ph] = acc.get(ph, 0.0) + dt
    return acc


for root, pat in (
    ("/root/log/coral_cem_full_g0_20261128", "candidate_??"),
    ("/root/log/coral_pilot_full_20261128", "episode_??"),
):
    print(f"=== {root} ===")
    for d in sorted(Path(root).glob(pat)):
        p = d / "states.csv"
        if not p.exists():
            continue
        acc = phase_times(p)
        print(d.name, " ".join(f"{k}={v:.1f}" for k, v in acc.items()))
