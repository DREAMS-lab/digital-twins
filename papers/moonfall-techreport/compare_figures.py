#!/usr/bin/env python3
"""With/without-optimization figure for the moonfall-dreams tech report.

    compare_figures.py LOG_DIR OUT_DIR

LOG_DIR holds cmp_base.jsonl, cmp_dith.jsonl and cmp_opt.jsonl (one +10 deg/s vision run
each from the hold, seed 7). Writes compare_close.pdf: true lateral and axial error in the
close against the remaining distance.
"""
import json
import os
import sys

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

RUNS = (("cmp_base", "baseline", "0.45", "-"),
        ("cmp_dith", "dither", "C0", "-"),
        ("cmp_opt", "dither + SDP thresholds", "C3", "--"))


def close_rows(path):
    rows = [json.loads(line) for line in open(path)]
    return [r for r in rows if r["stage"] == "close"]


def main():
    logs, out = sys.argv[1], sys.argv[2]
    plt.rcParams.update({"font.size": 8, "axes.grid": True, "grid.alpha": 0.3})
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(6.6, 2.4), sharex=True)
    for tag, label, colour, ls in RUNS:
        c = close_rows(os.path.join(logs, tag + ".jsonl"))
        d = np.array([r["d"] for r in c])
        rel = np.array([r["truth_rel_p"] for r in c])
        ax1.plot(d, 100 * np.hypot(rel[:, 0], rel[:, 1]), color=colour, ls=ls, lw=1, label=label)
        ax2.plot(d, 100 * (rel[:, 2] - d), color=colour, ls=ls, lw=1)
    for ax in (ax1, ax2):
        ax.set_xlim(1.5, 0.17)
        ax.set_xlabel("reference stand-off $d$ [m]")
    ax1.set_ylabel("true lateral error [cm]")
    ax2.set_ylabel("true axial error [cm]")
    ax2.axhline(0, color="k", lw=0.5)
    ax1.legend(frameon=False, fontsize=7)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "compare_close.pdf"))


if __name__ == "__main__":
    main()
