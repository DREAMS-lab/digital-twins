#!/usr/bin/env python3
"""Figures for the moonfall-dreams tech report.

    make_figures.py LOG_DIR FRAME_ROOT OUT_DIR

LOG_DIR holds moonfall_dock JSONL logs (runs/<tag>.jsonl from the twin) and the
campaign summary (campaign.txt); FRAME_ROOT holds report_cw/ (HUD frames,
record_frames.py) and report_cams/ (photographer cameras, report_cams.py). Geometry and optics
are imported from the twin's own modules so the figures cannot drift from the code.
"""
import glob
import json
import math
import os
import re
import sys

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Rectangle, Circle, FancyArrowPatch, Polygon  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "moonfall"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "moonfall", "behaviours"))
import mk_models as mk  # noqa: E402

# Optics and tag layout (same values as moonfall_vision; that module needs gz bindings).
WIDTH, HEIGHT, HFOV = 640, 480, 1.6
FX = (WIDTH / 2) / math.tan(HFOV / 2)
CAM_POS = np.array([-0.06, 0.0, 0.075])
R_BODY_OPT = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
PLATE_Z = -0.051
TAGS = {10: (0.0, 0.0, 0.14), 11: (0.11, 0.11, 0.05), 12: (-0.11, -0.11, 0.05)}
NEST_D, HOLD_D = 0.17, 1.5
MU_MOON, R_MOON, ALT = 4902.800e9, 1737.4e3, 100e3
N_MEAN = math.sqrt(MU_MOON / (R_MOON + ALT) ** 3)

plt.rcParams.update({"font.size": 9, "axes.titlesize": 9, "axes.labelsize": 9, "legend.fontsize": 8,
                     "xtick.labelsize": 8, "ytick.labelsize": 8, "figure.dpi": 150, "savefig.dpi": 300,
                     "axes.grid": True, "grid.alpha": 0.3, "font.family": "serif", "mathtext.fontset": "cm"})
STAGE_COL = {"arm": "#dddddd", "hold": "#cfe2f3", "match": "#fce5cd", "close": "#d9ead3",
             "latch": "#f4cccc", "docked": "#ead1dc"}


def load(path):
    return [json.loads(line) for line in open(path)]


def col(rows, key, idx=None):
    out = []
    for r in rows:
        v = r.get(key)
        if v is None:
            out.append(np.nan)
        elif idx is None:
            out.append(v)
        else:
            out.append(v[idx])
    return np.array(out, dtype=float)


def shade_stages(ax, rows, label=False):
    t = col(rows, "t")
    st = [r["stage"] for r in rows]
    i = 0
    done = set()
    while i < len(st):
        j = i
        while j + 1 < len(st) and st[j + 1] == st[i]:
            j += 1
        c = STAGE_COL.get(st[i], "#ffffff")
        ax.axvspan(t[i], t[j] if j + 1 >= len(t) else t[j + 1], color=c, alpha=0.6, lw=0,
                   label=st[i] if label and st[i] not in done else None)
        done.add(st[i])
        i = j + 1


# ---------------------------------------------------------------- geometry
def fig_geometry(out):
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(7.2, 3.9), gridspec_kw={"width_ratios": [1.05, 1]})
    d = 0.55
    # Side view, station x-z (chaser yaw-aligned during close).
    a1.add_patch(Rectangle((-0.15, -0.023), 0.30, 0.06, fc="#9aa3ad", ec="k", lw=0.6))
    a1.add_patch(Rectangle((-0.11, 0.036), 0.22, 0.008, fc="#1f3b8a", ec="k", lw=0.4))
    a1.add_patch(Circle((0, 0.07), 0.06, fc="#e8e8ec", ec="k", lw=0.6))
    a1.add_patch(Rectangle((-0.15, -0.05), 0.30, 0.01, fc="white", ec="k", lw=0.6))
    for tid, (x, y, s) in TAGS.items():
        a1.plot([x - s / 2, x + s / 2], [PLATE_Z, PLATE_Z], color="k", lw=2.2 if tid == 10 else 1.6)
    a1.text(0.16, -0.06, "tag plate\n$z_s=-0.051$", fontsize=7, va="top")
    a1.text(0.16, 0.03, "station", fontsize=7)
    zc = -d
    a1.add_patch(Rectangle((-0.15, zc - 0.023), 0.30, 0.06, fc="#9aa3ad", ec="k", lw=0.6))
    a1.add_patch(Rectangle((-0.07, zc - 0.06), 0.14, 0.05, fc="#e3b341", ec="k", lw=0.6))
    a1.add_patch(Rectangle((-0.012, zc + 0.065), 0.024, 0.07, fc="#dddddd", ec="k", lw=0.6))
    cx, cz = CAM_POS[0], zc + CAM_POS[2]
    a1.add_patch(Rectangle((cx - 0.012, cz - 0.01), 0.024, 0.02, fc="k"))
    half = math.atan((HEIGHT / 2) / FX)
    L = d + 0.02
    a1.add_patch(Polygon([[cx, cz], [cx - L * math.tan(half), cz + L], [cx + L * math.tan(half), cz + L]],
                         closed=True, fc="#7fb3ff", alpha=0.18, ec="#3070d0", lw=0.6))
    a1.text(-0.44, cz + 0.02, "up camera FOV\n(image $v$ axis $= +x_b$)", fontsize=7, color="#3070d0")
    a1.text(0.16, zc, "chaser", fontsize=7)
    a1.annotate("", xy=(0.27, 0), xytext=(0.27, zc), arrowprops=dict(arrowstyle="<->", lw=0.7))
    a1.text(0.28, zc / 2, "$d$", fontsize=9)
    a1.axhline(-NEST_D, color="r", lw=0.7, ls="--")
    a1.text(0.03, -NEST_D - 0.012, "nest $d=d_n=0.17$", color="r", fontsize=7, va="top")
    a1.annotate("", xy=(-0.38, 0.12), xytext=(-0.38, -0.02), arrowprops=dict(arrowstyle="->", lw=0.9))
    a1.annotate("", xy=(-0.24, -0.02), xytext=(-0.38, -0.02), arrowprops=dict(arrowstyle="->", lw=0.9))
    a1.text(-0.385, 0.13, "$z_s$", fontsize=8)
    a1.text(-0.23, -0.035, "$x_s$", fontsize=8)
    a1.text(-0.42, 0.20, "docking axis = $+Z$ (radial)", fontsize=7)
    a1.plot([0, 0], [zc - 0.1, 0.18], color="0.4", lw=0.6, ls="-.")
    a1.set_xlim(-0.45, 0.42)
    a1.set_ylim(zc - 0.12, 0.25)
    a1.set_aspect("equal")
    a1.set_xlabel("$x_s$ [m]")
    a1.set_ylabel("$z_s$ [m]")
    a1.set_title("(a) side view during close ($d=0.55$ m shown)")

    # Top view: nozzle layout (body FLU), channel k+1 = PX4 motor index.
    a2.add_patch(Rectangle((-0.065, -0.065), 0.13, 0.13, fc="#9aa3ad", ec="k", lw=0.6))
    for sx, sy in mk.TIPS:
        a2.plot([0, sx * mk.ARM], [0, sy * mk.ARM], color="0.25", lw=3)
        a2.add_patch(Rectangle((sx * (mk.ARM + 0.02) - 0.02, sy * (mk.ARM + 0.02) - 0.02), 0.04, 0.04,
                               fc="#c8c8cc", ec="k", lw=0.5))
    for k, (p, a) in enumerate(mk.nozzle_channels()):
        x, y = p[0] * (mk.ARM + 0.02) / mk.ARM, p[1] * (mk.ARM + 0.02) / mk.ARM
        if k < 4:
            a2.add_patch(FancyArrowPatch((x, y), (x + 0.09 * a[0], y + 0.09 * a[1]), arrowstyle="-|>",
                                         mutation_scale=9, color="#c0392b", lw=1.0))
            a2.text(x + 0.10 * a[0] + 0.005, y + 0.10 * a[1], f"{k + 1}", color="#c0392b", fontsize=8)
        else:
            a2.add_patch(Circle((x, y), 0.012, fc="white", ec="#2e7d32", lw=1.0))
            a2.plot(x, y, ".", color="#2e7d32", ms=3)
            a2.text(x - 0.045, y - 0.045, f"{k + 1}", color="#2e7d32", fontsize=8)
    a2.annotate("", xy=(0.11, 0), xytext=(0, 0), arrowprops=dict(arrowstyle="->", lw=0.9))
    a2.annotate("", xy=(0, 0.11), xytext=(0, 0), arrowprops=dict(arrowstyle="->", lw=0.9))
    a2.text(0.115, -0.01, "$x_b$", fontsize=8)
    a2.text(-0.025, 0.115, "$y_b$", fontsize=8)
    a2.text(-0.29, -0.30, "red: tangent pairs (ch. 1-4, $\\pm$ along arrow)\n"
            "green: body-$z$ pairs (ch. 5-8, $\\pm z_b$, out of page)", fontsize=7)
    a2.set_xlim(-0.30, 0.30)
    a2.set_ylim(-0.31, 0.30)
    a2.set_aspect("equal")
    a2.set_xlabel("$x_b$ [m]")
    a2.set_ylabel("$y_b$ [m]")
    a2.set_title("(b) nozzle blocks, top view (body FLU)")
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


def allocation_matrix():
    cols = []
    for p, a in mk.nozzle_channels():
        p, a = np.array(p), np.array(a)
        cols.append(np.r_[a, np.cross(p, a)] * mk.MAX_THRUST)
    return np.array(cols).T


# ---------------------------------------------------------------- orbit
def cw_stm(n, t):
    """State transition of the CW equations in the twin's axes: x along-track, y cross, z radial."""
    s, c = math.sin(n * t), math.cos(n * t)
    # standard form with radial r, along s:  (r, s, y)
    Phi_rr = np.array([[4 - 3 * c, 0, 0], [6 * (s - n * t), 1, 0], [0, 0, c]])
    Phi_rv = np.array([[s / n, 2 * (1 - c) / n, 0], [-2 * (1 - c) / n, (4 * s - 3 * n * t) / n, 0], [0, 0, s / n]])
    Phi_vr = np.array([[3 * n * s, 0, 0], [-6 * n * (1 - c), 0, 0], [0, 0, -n * s]])
    Phi_vv = np.array([[c, 2 * s, 0], [-2 * s, 4 * c - 3, 0], [0, 0, c]])
    return np.block([[Phi_rr, Phi_rv], [Phi_vr, Phi_vv]])


def fig_cw(out):
    n = N_MEAN
    T = 2 * math.pi / n
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(7.2, 2.9))
    for z0, lab in ((-1.5, "start $1.5$ m below (hold point)"), (-0.17, "start at the nest")):
        ts = np.linspace(0, T, 600)
        traj = np.array([cw_stm(n, t) @ np.array([z0, 0, 0, 0, 0, 0]) for t in ts])
        a1.plot(traj[:, 1], traj[:, 0], label=lab)
    a1.set_xlabel("along-track $X$ [m]")
    a1.set_ylabel("radial $Z$ [m]")
    a1.set_title("(a) free drift over one orbit (%.1f min)" % (T / 60))
    a1.legend(loc="lower left")
    ts = np.linspace(0, 300, 300)
    for z0, ls in ((-1.5, "-"), (-0.5, "--")):
        traj = np.array([cw_stm(n, t) @ np.array([z0, 0, 0, 0, 0, 0]) for t in ts])
        a2.plot(ts, 100 * (traj[:, 0] - z0), ls, color="C0", label=f"radial, $Z_0={z0}$ m")
        a2.plot(ts, 100 * traj[:, 1], ls, color="C3", label=f"along-track, $Z_0={z0}$ m")
    a2.set_xlabel("time [s]")
    a2.set_ylabel("displacement [cm]")
    a2.set_title("(b) first 300 s (a docking attempt)")
    a2.legend(loc="upper left", fontsize=7)
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


# ---------------------------------------------------------------- optics
def project(points_station, d, yaw=0.0):
    """Pixel coordinates of station-frame points seen by a chaser at z=-d, yaw-aligned (+yaw offset)."""
    c, s = math.cos(yaw), math.sin(yaw)
    Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    body = (Rz.T @ (points_station - np.array([0, 0, -d])).T).T
    opt = (R_BODY_OPT.T @ (body - CAM_POS).T).T
    z = opt[:, 2]
    return np.c_[FX * opt[:, 0] / z + WIDTH / 2, FX * opt[:, 1] / z + HEIGHT / 2], z


def tag_pts(tid):
    x, y, s = TAGS[tid]
    return np.array([[x + sx * s / 2, y + sy * s / 2, PLATE_Z] for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))])


def visible(tid, d, yaw=0.0, margin=3, min_px=12):
    uv, z = project(tag_pts(tid), d, yaw)
    if np.any(z < 0.03):
        return False, 0.0
    inside = np.all((uv[:, 0] > margin) & (uv[:, 0] < WIDTH - margin)
                    & (uv[:, 1] > margin) & (uv[:, 1] < HEIGHT - margin))
    side = np.mean(np.linalg.norm(np.roll(uv, -1, axis=0) - uv, axis=1))
    return bool(inside and side >= min_px), side


def fig_visibility(out, vision_logs):
    ds = np.linspace(0.17, 1.6, 400)
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(7.2, 2.9))
    for tid, c in ((10, "C0"), (11, "C1"), (12, "C2")):
        side = [visible(tid, d)[1] for d in ds]
        vis = np.array([visible(tid, d)[0] for d in ds], dtype=float)
        a1.plot(ds, side, color=c, label=f"tag {tid} ({TAGS[tid][2] * 100:.0f} cm)")
        a1.fill_between(ds, 0, np.where(vis > 0, np.array(side), np.nan), color=c, alpha=0.12)
    a1.axhline(12, color="k", lw=0.6, ls=":")
    a1.text(1.15, 14, "12 px decode floor", fontsize=7)
    a1.set_yscale("log")
    a1.set_xlabel("stand-off $d$ [m]")
    a1.set_ylabel("mean tag side in image [px]")
    a1.set_title("(a) predicted size; shaded = fully in frame")
    a1.legend(loc="upper right")
    # observed: fraction of log rows (fresh fixes) containing each id, binned by d
    bins = np.linspace(0.15, 1.55, 29)
    counts = {10: np.zeros(len(bins) - 1), 11: np.zeros(len(bins) - 1), 12: np.zeros(len(bins) - 1)}
    total = np.zeros(len(bins) - 1)
    for rows in vision_logs:
        for r in rows:
            if r["stage"] not in ("close", "latch") or r.get("fix_age") is None:
                continue
            k = np.searchsorted(bins, r["d"]) - 1
            if not 0 <= k < len(total):
                continue
            total[k] += 1
            if r["fix_age"] < 0.2:
                for tid in r.get("tags") or []:
                    counts[tid][k] += 1
    mid = 0.5 * (bins[1:] + bins[:-1])
    for tid, c in ((10, "C0"), (11, "C1"), (12, "C2")):
        with np.errstate(invalid="ignore"):
            a2.plot(mid, counts[tid] / total, "o-", ms=3, color=c, label=f"tag {tid} observed")
        pred = np.array([visible(tid, d)[0] for d in mid], dtype=float)
        a2.plot(mid, pred, ls="--", color=c, lw=0.8)
    with np.errstate(invalid="ignore"):
        fresh = sum(counts[t] for t in counts) > 0
    a2.set_xlabel("stand-off $d$ [m]")
    a2.set_ylabel("share of samples with tag in fix")
    a2.set_title("(b) observed in close (dots) vs predicted (dashed)")
    a2.set_ylim(-0.05, 1.05)
    a2.legend(loc="center right", fontsize=7)
    del fresh
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


# ---------------------------------------------------------------- runs
def fig_timeseries(out, rows, title):
    t = col(rows, "t")
    fig, ax = plt.subplots(5, 1, figsize=(7.2, 8.2), sharex=True)
    for a in ax:
        shade_stages(a, rows, label=(a is ax[0]))
    ax[0].plot(t, col(rows, "d"), "k", lw=1, label="stand-off ref. $d$")
    ax[0].set_ylabel("$d$ [m]")
    ax[0].legend(loc="upper right", ncol=4, fontsize=7)
    ax[0].set_title(title)
    # Chaser relative to the moving reference p_s + R_s (0, 0, -d): lateral (off the
    # docking axis) and axial (stand-off minus d), true and, on vision, estimated.
    live = np.array([r["stage"] not in ("docked",) for r in rows])
    rt = np.array([r.get("r_truth") or [np.nan] * 3 for r in rows], dtype=float)
    if np.all(np.isnan(rt)):
        rt = np.array([r["truth_rel_p"] for r in rows], dtype=float) * [1, 1, -1]
    re_ = np.array([r.get("r_est") or [np.nan] * 3 for r in rows], dtype=float)
    dref = col(rows, "d")
    for arr, ls, who in ((rt, "-", "true"), (re_, "--", "est.")):
        lat = np.where(live, 100 * np.hypot(arr[:, 0], arr[:, 1]), np.nan)
        ax_ = np.where(live, 100 * (arr[:, 2] - dref), np.nan)
        ax[1].plot(t, lat, ls, color="C0", lw=0.8, label=f"lateral ({who})")
        ax[1].plot(t, ax_, ls, color="C3", lw=0.8, label=f"axial $r_Z-d$ ({who})")
    ax[1].axhline(0, color="k", lw=0.5)
    ax[1].set_ylim(-8, 12)
    ax[1].set_ylabel("tracking error [cm]")
    ax[1].legend(loc="upper right", fontsize=7, ncol=2)
    ax[2].plot(t, np.degrees(col(rows, "station_wz")), color="k", lw=0.9, label="station $\\omega_z$ (truth)")
    ax[2].plot(t, np.degrees(col(rows, "chaser_wz")), color="C1", lw=0.9, label="chaser $\\omega_z$ (truth)")
    ax[2].set_ylabel("spin rate [deg/s]")
    ax[2].legend(loc="center right", fontsize=7)
    ax[3].plot(t, col(rows, "e_yaw"), color="C2", lw=0.8, label="yaw error (est.)")
    ax[3].plot(t, col(rows, "rate_err"), color="C4", lw=0.8, label="rate error (est.) [deg/s]")
    ax[3].set_ylabel("[deg], [deg/s]")
    ax[3].set_ylim(-6, 6)
    ax[3].legend(loc="upper right", fontsize=7)
    for i, (c, lab) in enumerate((("C0", "$F_x$"), ("C1", "$F_y$"), ("C2", "$F_z$"))):
        ax[4].plot(t, col(rows, "f_chaser", i), color=c, lw=0.8, label=lab)
    ax4b = ax[4].twinx()
    ax4b.plot(t, 1000 * col(rows, "t_chaser", 2), color="C3", lw=0.8, label="$\\tau_z$")
    ax4b.set_ylabel("$\\tau_z$ [mN m]", color="C3")
    ax4b.grid(False)
    ax[4].set_ylabel("body force [N]")
    ax[4].set_xlabel("mission time [s]")
    ax[4].legend(loc="upper left", ncol=3, fontsize=7)
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


def fig_gate(out, rows):
    """Why a strict streak never fires on vision, and what the windowed share does."""
    m = [r for r in rows if r["stage"] == "match"]
    t = col(m, "t")
    t = t - t[0]
    e = col(m, "e_pos")
    ey = col(m, "e_yaw")
    re_ = col(m, "rate_err")
    ok = (e < 0.05) & (np.abs(ey) < 3.0) & (re_ < 2.0) & (t > 15.0)
    dt = np.median(np.diff(t))
    win = int(round(5.0 / dt))
    share = np.array([ok[max(0, i - win + 1):i + 1].mean() if t[i] > 5 else np.nan for i in range(len(ok))])
    streak = np.zeros(len(ok))
    for i in range(len(ok)):
        streak[i] = (streak[i - 1] + dt if i else dt) if ok[i] else 0.0
    fig, ax = plt.subplots(3, 1, figsize=(7.2, 4.6), sharex=True)
    ax[0].plot(t, 100 * e, lw=0.7, color="C0", label="estimated axis error [cm]")
    ax[0].axhline(5, color="k", lw=0.6, ls=":")
    ax0b = ax[0].twinx()
    ax0b.plot(t, re_, lw=0.7, color="C4", label="rate error [deg/s]")
    ax0b.axhline(2, color="C4", lw=0.6, ls=":")
    ax0b.grid(False)
    ax[0].set_ylabel("[cm]")
    ax0b.set_ylabel("[deg/s]", color="C4")
    ax[0].set_title("run vision_cw_04 (match stage, old strict gate): gates pass 86-87% of samples")
    ax[1].fill_between(t, 0, ok.astype(float), step="post", color="C2", alpha=0.5, lw=0)
    ax[1].set_ylabel("all gates ok")
    ax[1].set_yticks([0, 1])
    ax[2].plot(t, streak, color="C3", lw=0.9, label="unbroken streak [s] (needs 5 s)")
    ax2b = ax[2].twinx()
    ax2b.plot(t, share, color="C0", lw=0.9, label="share ok, last 5 s (needs 0.9)")
    ax2b.axhline(0.9, color="C0", lw=0.6, ls=":")
    ax2b.set_ylim(0, 1.05)
    ax2b.grid(False)
    ax[2].axhline(5, color="C3", lw=0.6, ls=":")
    ax[2].set_ylabel("streak [s]", color="C3")
    ax2b.set_ylabel("windowed share", color="C0")
    ax[2].set_xlabel("time in match [s]")
    first = np.where(share >= 0.9)[0]
    if len(first):
        ax[2].axvline(t[first[0]], color="C0", lw=0.8, ls="--")
        ax[2].text(t[first[0]] + 1, 4.0, "windowed gate\nwould fire", fontsize=7, color="C0")
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)
    return float(t[first[0]]) if len(first) else None


def perception_rows(logs):
    """(d, range err, lateral err, yaw err, tilt, n_tags, reproj, age) for fresh fixes vs truth."""
    out = []
    for rows in logs:
        for r in rows:
            if "fix_p" not in r or r.get("fix_age_s") is None or r["fix_age_s"] > 0.12:
                continue
            if r["stage"] in ("docked",):
                continue
            p, q = np.array(r["fix_p"]), np.array(r["truth_rel_p"])
            dp = p - q
            yaw_e = (r["fix_yaw"] - r["truth_rel_yaw"] + 180) % 360 - 180
            z_cam = q[2] + PLATE_Z - CAM_POS[2]
            out.append((z_cam, dp[2], math.hypot(dp[0], dp[1]), yaw_e, r["fix_tilt"], len(r["fix_ids"]),
                        r["fix_err"], r["fix_age_s"]))
    return np.array(out)


def fig_perception(out, P):
    fig, ax = plt.subplots(2, 2, figsize=(7.2, 5.2))
    n = P[:, 5]
    for k, (lab, c) in enumerate(((1, "C0"), (2, "C1"), (3, "C2"))):
        sel = n == lab
        if not sel.any():
            continue
        ax[0, 0].plot(P[sel, 0], 100 * P[sel, 1], ".", ms=2, color=c, label=f"{lab} tag(s)")
        ax[0, 1].plot(P[sel, 0], 1000 * P[sel, 2], ".", ms=2, color=c)
        ax[1, 0].plot(P[sel, 0], P[sel, 3], ".", ms=2, color=c)
        ax[1, 1].plot(P[sel, 0], P[sel, 4], ".", ms=2, color=c)
    zz = np.linspace(0.3, 1.5, 50)
    for sig in (0.1, 0.3):
        # one-sigma single-tag (tag 10) model, eqs. (erange), (eyaw), (etilt)
        sz = zz ** 2 * sig / (math.sqrt(2) * FX * 0.14)
        ax[0, 0].plot(zz, 100 * sz, "k:", lw=0.7)
        ax[0, 0].plot(zz, -100 * sz, "k:", lw=0.7)
        spsi = np.degrees(zz * sig / (math.sqrt(2) * FX * 0.14))
        ax[1, 0].plot(zz, spsi, "k:", lw=0.7)
        ax[1, 0].plot(zz, -spsi, "k:", lw=0.7)
        ax[1, 1].plot(zz, np.degrees(2 * zz ** 2 * sig / (FX * 0.14 ** 2)), "k:", lw=0.7)
        ax[1, 1].text(zz[-1], np.degrees(2 * zz[-1] ** 2 * sig / (FX * 0.14 ** 2)), f" {sig} px", fontsize=6)
    ax[0, 0].set_ylabel("range error $\\delta z$ [cm]")
    ax[0, 0].legend(loc="lower left", markerscale=4)
    ax[0, 1].set_ylabel("lateral error [mm]")
    ax[1, 0].set_ylabel("yaw error [deg]")
    ax[1, 1].set_ylabel("estimated tilt [deg] (truth $\\approx 0$)")
    for a in ax.ravel():
        a.set_xlabel("camera-to-station range $z$ [m]")
    ax[0, 0].set_title("(a) axial range")
    ax[0, 1].set_title("(b) lateral")
    ax[1, 0].set_title("(c) in-plane rotation (spin phase)")
    ax[1, 1].set_title("(d) out-of-plane tilt (docking-axis direction)")
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


def fig_filter(out, rows):
    v = [r for r in rows if "r_est" in r and r["stage"] in ("hold", "match", "close", "latch")]
    t = col(v, "t")
    re_ = np.array([r["r_est"] for r in v])
    rt = np.array([r["r_truth"] for r in v])
    fig, ax = plt.subplots(3, 1, figsize=(7.2, 5.4), sharex=True)
    for a in ax:
        shade_stages(a, v)
    for i, (c, lab) in enumerate((("C0", "X"), ("C1", "Y"), ("C2", "Z"))):
        ax[0].plot(t, 100 * (re_[:, i] - rt[:, i]), color=c, lw=0.8, label=f"$\\hat r_{lab} - r_{lab}$")
    ax[0].set_ylabel("relative-position\nerror [cm]")
    ax[0].legend(loc="upper left", ncol=3, fontsize=7)
    ax[1].plot(t, col(v, "psidot_est"), color="C4", lw=0.8, label="$\\hat{\\dot\\psi}_s$ (filter)")
    ax[1].plot(t, np.degrees(col(v, "station_wz")), color="k", lw=0.8, label="$\\omega_{s,z}$ (truth)")
    ax[1].set_ylabel("station spin\n[deg/s]")
    ax[1].legend(loc="lower right", fontsize=7)
    ax[2].plot(t, col(v, "fix_age"), color="C3", lw=0.8)
    ax[2].set_ylabel("fix age [s]")
    ax[2].set_xlabel("mission time [s]")
    ax[2].set_yscale("log")
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


def fig_trajectories(out, runs):
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(7.2, 3.0))
    for name, rows in runs:
        c = [r for r in rows if r["stage"] in ("close", "latch") and "truth_rel_p" in r]
        if not c:
            continue
        rel = np.array([r["truth_rel_p"] for r in c])
        d = rel[:, 2]
        lat = 100 * np.hypot(rel[:, 0], rel[:, 1])
        a1.plot(d, lat, lw=0.8, label=name.replace("camp_", "").replace("_m", " -").replace("_", " +"))
        a2.plot(col(c, "t") - c[0]["t"], col(c, "ang_truth_deg"), lw=0.8)
    a1.invert_xaxis()
    a1.set_xlabel("true axial stand-off [m]")
    a1.set_ylabel("true lateral offset [cm]")
    a1.set_title("(a) close: lateral offset from the axis")
    a1.legend(fontsize=6, ncol=2)
    a2.set_xlabel("time since close began [s]")
    a2.set_ylabel("true attitude error [deg]")
    a2.set_title("(b) close: relative attitude")
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


def fig_campaign(out, results):
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(7.2, 2.8))
    for mode, mk_, c in (("vision", "o", "C0"), ("truth", "s", "C3")):
        r = [x for x in results if x["mode"] == mode and x["attach"] is not None]
        if not r:
            continue
        a1.plot([x["spin"] for x in r], [100 * x["attach"][0] for x in r], mk_, color=c, label=mode)
        a2.plot([x["spin"] for x in r], [x["attach"][1] for x in r], mk_, color=c, label=mode)
        for x in r:
            a1.annotate(f"{x['t_dock']:.0f}s", (x["spin"], 100 * x["attach"][0]), fontsize=6,
                        xytext=(3, 3), textcoords="offset points")
    a1.axhline(10, color="k", ls=":", lw=0.7)
    a1.text(-15, 9.0, "latch limit 10 cm", fontsize=7)
    a1.set_xlabel("station spin [deg/s]")
    a1.set_ylabel("true position error at attach [cm]")
    a1.legend(fontsize=7)
    a2.set_xlabel("station spin [deg/s]")
    a2.set_ylabel("true attitude error at attach [deg]")
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


def summarize(rows):
    """Mission time at which each stage was first entered."""
    st = {}
    for r in rows:
        st.setdefault(r["stage"], r["t"])
    return st


# ---------------------------------------------------------------- frames
def frame_time(path):
    return float(re.search(r"_(\d+\.\d+)\.png$", path).group(1))


def nearest(frames, t):
    return min(frames, key=lambda f: abs(frame_time(f) - t))


def fig_filmstrip(out, frame_dir, rows, picks):
    from PIL import Image, ImageDraw, ImageFont
    sim0 = rows[0]["sim_t"] - rows[0]["t"]
    huds = sorted(glob.glob(os.path.join(frame_dir, "hud_*.png")))
    ims = []
    for t_mission, label in picks:
        im = Image.open(nearest(huds, sim0 + t_mission)).convert("RGB")
        dr = ImageDraw.Draw(im)
        try:
            font = ImageFont.truetype("DejaVuSans-Bold.ttf", 22)
        except OSError:
            font = ImageFont.load_default()
        dr.rectangle((0, 440, 330, 480), fill=(0, 0, 0))
        dr.text((8, 446), label, fill=(255, 220, 80), font=font)
        ims.append(im)
    w, h = ims[0].size
    cols = 2
    rows_n = math.ceil(len(ims) / cols)
    sheet = Image.new("RGB", (w * cols + 8 * (cols - 1), h * rows_n + 8 * (rows_n - 1)), "white")
    for i, im in enumerate(ims):
        sheet.paste(im, ((i % cols) * (w + 8), (i // cols) * (h + 8)))
    sheet.save(out)


def fig_scene(out, frame_dir, rows, picks):
    """Photographer-camera frames, wide (top row) and close (bottom row)."""
    from PIL import Image, ImageDraw, ImageFont
    sim0 = rows[0]["sim_t"] - rows[0]["t"]
    try:
        font = ImageFont.truetype("DejaVuSans-Bold.ttf", 34)
    except OSError:
        font = ImageFont.load_default()
    tiles = []
    for kind in ("wide", "close"):
        frames = sorted(glob.glob(os.path.join(frame_dir, f"{kind}_*.png")))
        for t_mission, label in picks[kind]:
            im = Image.open(nearest(frames, sim0 + t_mission)).convert("RGB")
            ImageDraw.Draw(im).text((24, 20), label, fill=(255, 220, 80), font=font)
            tiles.append(im)
    w, h = tiles[0].size
    sheet = Image.new("RGB", (3 * w + 16, 2 * h + 8), "white")
    for i, im in enumerate(tiles):
        sheet.paste(im, ((i % 3) * (w + 8), (i // 3) * (h + 8)))
    sheet.thumbnail((2400, 2400))
    sheet.save(out)


def main():
    log_dir, frame_root, out = sys.argv[1:4]
    frame_dir = os.path.join(frame_root, "report_cw")
    os.makedirs(out, exist_ok=True)
    fig_geometry(f"{out}/geometry.pdf")
    fig_cw(f"{out}/cw_drift.pdf")
    B = allocation_matrix()
    np.set_printoptions(precision=4, suppress=True)
    print("allocation B (rows Fx Fy Fz Mx My Mz):\n", B, "\nrank", np.linalg.matrix_rank(B))
    print("null space:\n", np.round(np.linalg.svd(B)[2][-2:], 3))
    print("n =", N_MEAN, "T =", 2 * math.pi / N_MEAN / 60, "min")
    logs = {os.path.basename(p)[:-6]: load(p) for p in glob.glob(f"{log_dir}/*.jsonl")}
    vision = [v for k, v in logs.items() if "vision" in k]
    fig_visibility(f"{out}/visibility.pdf", vision)
    rc = logs["report_cw"]
    for tag, title in (("camp_vision_10", "vision guidance, station spin +10 deg/s (run camp_vision_10)"),
                       ("camp_truth_15", "truth guidance, station spin +15 deg/s (run camp_truth_15)")):
        if tag in logs:
            fig_timeseries(f"{out}/timeseries_{tag}.pdf", logs[tag], title)
    t_fire = fig_gate(f"{out}/gate.pdf", logs["vision_cw_04"])
    print("windowed gate would fire at", t_fire, "s into match")
    fig_filmstrip(f"{out}/hud_filmstrip.png", frame_dir, rc,
                  [(6, "hold, d = 1.50 m"), (21, "match, spinning up"), (43, "close, d = 1.01 m"),
                   (58, "close, d = 0.42 m"), (61, "close, d = 0.30 m"), (66, "docked")])
    if "report_cams" in logs:
        fig_scene(f"{out}/scene.png", os.path.join(frame_root, "report_cams"), logs["report_cams"],
                  {"wide": [(6, "hold, d = 1.5 m"), (46, "close, d = 0.95 m"), (71, "docked, spinning")],
                   "close": [(21, "match"), (62, "close, d = 0.30 m"), (71, "docked")]})
    P = perception_rows([v for k, v in logs.items() if k.startswith("camp_")])
    if len(P):
        fig_perception(f"{out}/perception.pdf", P)
        print("perception samples", len(P))
        for lo, hi in ((0.1, 0.3), (0.3, 0.6), (0.6, 1.0), (1.0, 1.4)):
            s = (P[:, 0] >= lo) & (P[:, 0] < hi)
            if s.any():
                print(f"z {lo}-{hi}: n={s.sum()} range bias {100 * np.mean(P[s, 1]):.2f} cm "
                      f"sd {100 * np.std(P[s, 1]):.2f} "
                      f"lat rms {1000 * np.sqrt(np.mean(P[s, 2] ** 2)):.1f} mm yaw sd {np.std(P[s, 3]):.3f} "
                      f"tilt med {np.median(P[s, 4]):.2f} p90 {np.percentile(P[s, 4], 90):.2f} "
                      f"reproj med {np.median(P[s, 6]):.2f} age med {np.median(P[s, 7]):.3f}")
    if "camp_vision_m15" in logs:
        fig_filter(f"{out}/filter.pdf", logs["camp_vision_m15"])
    camp = sorted((k, v) for k, v in logs.items() if k.startswith("camp_"))
    if camp:
        fig_trajectories(f"{out}/trajectories.pdf", camp)
    # Verdicts and attach errors from the campaign summary lines:
    #   camp_vision_5 vision 5 RESULT docked (0.0064, 0.91)
    verdict = {}
    summary = os.path.join(log_dir, "campaign.txt")
    if os.path.exists(summary):
        for line in open(summary):
            m = re.match(r"(\S+) (\S+) (\S+) RESULT (\S+) (.*)$", line.strip())
            if m:
                att = re.findall(r"[-\d.]+", m.group(5))
                verdict[m.group(1)] = (m.group(4), (float(att[0]), float(att[1])) if len(att) == 2 else None)
    results = []
    for k, v in camp:
        mode = "vision" if "vision" in k else "truth"
        spin = float(k.split("_")[-1].replace("m", "-"))
        st = summarize(v)
        res, att = verdict.get(k, (None, None))
        hold = [r for r in v if r["stage"] in ("hold", "match") and r.get("e_pos") is not None]
        results.append({"name": k, "mode": mode, "spin": spin, "result": res, "attach": att,
                        "t_dock": st.get("docked", float("nan")), "stages": st,
                        "match_e_truth_med": float(np.median([r["e_truth"] for r in hold])) if hold else None})
    if results:
        fig_campaign(f"{out}/campaign.pdf", results)
        json.dump(results, open(f"{out}/campaign.json", "w"), indent=1)


if __name__ == "__main__":
    main()
