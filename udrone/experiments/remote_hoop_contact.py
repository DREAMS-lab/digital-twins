#!/usr/bin/env python3
"""Replay hoop episodes against the collision geometry: did the hull touch the ring?

Ring: 12 cylinders (r 0.045, length 0.28) tangent to a 0.5 m circle at
(6, 0, -4.626) in the x = 6 plane (kiwanis_lake/model.sdf). Hull: xudrone
collision boxes, together 0.31 x 0.222 x 0.222 m about base_link.
Clearance = min distance from the hull surface to a segment axis, minus 0.045.
Read-only. Usage: remote_hoop_contact.py <label>=<root> ...
"""
import csv
import json
import math
import os
import statistics
import sys

C = (6.0, 0.0, -4.626)
R = 0.5
TUBE = 0.045
HALF = (0.155, 0.111, 0.111)
TOUCH = 0.005
NEAR = 0.03

SEGS = []
for k in range(12):
    phi = math.radians(30.0 * k)
    c = (C[0], C[1] + R * math.sin(phi), C[2] + R * math.cos(phi))
    t = (0.0, math.cos(phi), -math.sin(phi))
    SEGS.append((c, t))

PTS = []
xs = [HALF[0] * (i / 3.0 - 1.0) for i in range(7)]
ys = [HALF[1] * (i / 2.0 - 1.0) for i in range(5)]
for bx in xs:
    for by in ys:
        for bz in ys:
            if abs(abs(bx) - HALF[0]) < 1e-9 or abs(abs(by) - HALF[1]) < 1e-9 or abs(abs(bz) - HALF[1]) < 1e-9:
                PTS.append((bx, by, bz))


def axes(roll, pitch, yaw):
    cp, sp, cy, sy = math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    f = (cp * cy, cp * sy, -sp)            # pitch positive nose-down, z up
    l0 = (-sy, cy, 0.0)
    u0 = (sp * cy, sp * sy, cp)
    cr, sr = math.cos(roll), math.sin(roll)
    l = tuple(l0[i] * cr + u0[i] * sr for i in range(3))
    u = tuple(-l0[i] * sr + u0[i] * cr for i in range(3))
    return f, l, u


def seg_dist(p):
    best = 1e9
    for c, t in SEGS:
        d = (p[0] - c[0], p[1] - c[1], p[2] - c[2])
        a = max(-0.14, min(0.14, d[1] * t[1] + d[2] * t[2]))
        q = (d[0], d[1] - a * t[1], d[2] - a * t[2])
        best = min(best, math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]))
    return best


def clearance(pos, rpy):
    f, l, u = axes(*rpy)
    best, who = 1e9, None
    for b in PTS:
        p = tuple(pos[i] + b[0] * f[i] + b[1] * l[i] + b[2] * u[i] for i in range(3))
        d = seg_dist(p) - TUBE
        if d < best:
            best, who = d, (b, p)
    return best, who


def part(b):
    lon = "nose" if b[0] > 0.06 else ("tail" if b[0] < -0.06 else "mid")
    return lon


def ring_side(p):
    y, z = p[1] - C[1], p[2] - C[2]
    ang = math.degrees(math.atan2(y, z))   # 0 top, +90 north
    if abs(ang) <= 45:
        return "top"
    if abs(ang) >= 135:
        return "bottom"
    return "north" if ang > 0 else "south"


def analyse(traj):
    rows = []
    with open(traj) as fh:
        for r in csv.DictReader(fh):
            try:
                rows.append((float(r["sim_t"]), float(r["x"]), float(r["y"]), float(r["z"]),
                             float(r["vx"]), float(r["vy"]), float(r["vz"]),
                             float(r["roll"]), float(r["pitch"]), float(r["yaw"]), r.get("mode", "")))
            except (KeyError, ValueError):
                continue
    if len(rows) < 20:
        return None
    out = {"rows": len(rows), "min_clear": 1e9, "touch_rows": 0, "near_rows": 0, "events": 0,
           "crossings": 0, "modes": sorted({r[10] for r in rows})}
    last_touch = -1e9
    prev = None
    a_near, a_far = [], []
    for r in rows:
        t, x, y, z = r[0], r[1], r[2], r[3]
        rad = math.hypot(y - C[1], z - C[2])
        s = x - C[0]
        if prev is not None and t > prev[0]:
            dt = t - prev[0]
            a = math.dist(r[4:7], prev[4:7]) / dt
            (a_near if (abs(s) < 0.6 and rad < 0.9) else a_far).append(a)
            ps = prev[1] - C[0]
            if (ps < 0) != (s < 0) and rad < 0.75:
                out["crossings"] += 1
                if "cross" not in out:
                    w = abs(ps) / (abs(ps) + abs(s)) if (abs(ps) + abs(s)) > 0 else 0.0
                    yaw_ax = 0.0 if r[4] >= 0 else math.pi
                    dyaw = (r[9] - yaw_ax + math.pi) % (2 * math.pi) - math.pi
                    out["cross"] = {
                        "radial": prev_rad + w * (rad - prev_rad),
                        "y": y - C[1], "z": z - C[2], "dir": 1 if r[4] >= 0 else -1,
                        "speed": math.sqrt(r[4] ** 2 + r[5] ** 2 + r[6] ** 2),
                        "v_lat": math.hypot(r[5], r[6]),
                        "pitch_deg": math.degrees(r[8]), "yaw_err_deg": math.degrees(dyaw),
                    }
        prev, prev_rad = r, rad
        if abs(s) > 0.5 or rad > 1.0:
            continue
        cl, who = clearance((x, y, z), (r[7], r[8], r[9]))
        if cl <= NEAR:
            out["near_rows"] += 1
        if cl <= TOUCH:
            out["touch_rows"] += 1
            if t - last_touch > 1.0:
                out["events"] += 1
                if "first" not in out:
                    yaw_ax = 0.0 if r[4] >= 0 else math.pi
                    dyaw = (r[9] - yaw_ax + math.pi) % (2 * math.pi) - math.pi
                    out["first"] = {
                        "s": s, "radial": rad, "clear": cl, "hull": part(who[0]), "side": ring_side(who[1]),
                        "pitch_deg": math.degrees(r[8]), "yaw_err_deg": math.degrees(dyaw),
                        "speed": math.sqrt(r[4] ** 2 + r[5] ** 2 + r[6] ** 2), "mode": r[10],
                        "y": y - C[1], "z": z - C[2], "before_cross": "cross" not in out,
                    }
            last_touch = t
        if cl < out["min_clear"]:
            out["min_clear"] = cl
            out["min_at"] = {"s": s, "radial": rad, "hull": part(who[0]), "side": ring_side(who[1]),
                             "pitch_deg": math.degrees(r[8])}
    out["a_near_max"] = max(a_near) if a_near else None
    out["a_far_p99"] = sorted(a_far)[int(0.99 * (len(a_far) - 1))] if a_far else None
    # Convention checks: yaw vs course, pitch sign vs climb.
    dy, n = 0.0, 0
    for r in rows:
        if math.hypot(r[4], r[5]) > 0.25:
            d = (r[9] - math.atan2(r[5], r[4]) + math.pi) % (2 * math.pi) - math.pi
            dy += abs(d)
            n += 1
    out["yaw_vs_course_deg"] = math.degrees(dy / n) if n else None
    return out


def episodes(root):
    for d, sub, files in os.walk(root):
        if "traj.csv" in files and "_hoop_" in os.path.basename(d):
            ep = os.path.dirname(os.path.dirname(d))
            yield ep, os.path.join(d, "traj.csv")


def load(path):
    try:
        return json.load(open(path))
    except (OSError, ValueError):
        return {}


ALL = {}
for arg in sys.argv[1:]:
    label, root = arg.split("=", 1)
    res = []
    for ep, traj in sorted(episodes(root)):
        summ = load(os.path.join(ep, "summary.json"))
        if not summ:
            continue                      # still flying
        a = analyse(traj)
        if a is None:
            continue
        v = summ.get("hoop_verdict") or load(os.path.join(ep, "hoop_verdict.json"))
        rel = os.path.relpath(ep, root)
        cand = rel.split(os.sep)[0]
        theta = load(os.path.join(root, cand + "_theta.json"))
        a.update({"ep": rel, "cand": cand, "pass": bool(summ.get("hoop_pass")), "sim_s": summ.get("hoop_sim_s"),
                  "reacq": v.get("reacquire_n"), "plane_radial": (v.get("plane") or {}).get("radial"),
                  "theta": {k: theta.get(k) for k in ("punch_mps", "gate_standoff_m", "hoop_cruise_mps")}})
        res.append(a)
    ALL[label] = res
    n = len(res)
    if not n:
        print(f"## {label}: no finished episodes")
        continue
    touched = [e for e in res if e["events"] > 0]
    nearonly = [e for e in res if e["events"] == 0 and e["near_rows"] > 0]
    passed = [e for e in res if e["pass"]]
    print(f"\n## {label}  {root}")
    print(f"episodes {n}  pass {len(passed)}  hull touched ring {len(touched)} ({100 * len(touched) // n}%)"
          f"  within 3 cm only {len(nearonly)}  passes that touched {sum(1 for e in passed if e['events'])}")
    print(f"modes {res[0]['modes']}  yaw-vs-course {res[0]['yaw_vs_course_deg']:.1f} deg")
    cr = [e["cross"]["radial"] for e in res if "cross" in e]
    if cr:
        print(f"centre radial offset at first plane crossing: median {statistics.median(cr):.3f}  max {max(cr):.3f}  (n {len(cr)})")
    mc = [e["min_clear"] for e in res if e["min_clear"] < 1e8]
    if mc:
        print(f"min hull-to-tube clearance: median {statistics.median(mc) * 100:.1f} cm  worst {min(mc) * 100:.1f} cm")
    for key in ("hull", "side", "mode"):
        cnt = {}
        for e in touched:
            cnt[e["first"][key]] = cnt.get(e["first"][key], 0) + 1
        print(f"first touch by {key}: {cnt}")
    bc = sum(1 for e in touched if e["first"]["before_cross"])
    print(f"first touch before the centre crossed the plane: {bc} of {len(touched)}")
    if touched:
        print("first-touch |pitch| median %.0f deg, |yaw err| median %.0f deg, speed median %.2f m/s, centre radial median %.2f m" % (
            statistics.median(abs(e["first"]["pitch_deg"]) for e in touched),
            statistics.median(abs(e["first"]["yaw_err_deg"]) for e in touched),
            statistics.median(e["first"]["speed"] for e in touched),
            statistics.median(e["first"]["radial"] for e in touched)))
    t_s = [e["sim_s"] for e in touched if e["sim_s"] is not None]
    c_s = [e["sim_s"] for e in res if e["events"] == 0 and e["sim_s"] is not None]
    if t_s and c_s:
        print(f"hoop sim-s: touched median {statistics.median(t_s):.0f} (n {len(t_s)})  clean median {statistics.median(c_s):.0f} (n {len(c_s)})")
    if "--rows" in os.environ.get("SHOW", "") or label.startswith("v2"):
        for e in res:
            f = e.get("first")
            c = e.get("cross", {})
            th = e["theta"]
            print(f"  {e['ep']:<22} pass={int(e['pass'])} sim_s={e['sim_s']} reacq={e['reacq']} cross_n={e['crossings']}"
                  f" cross_rad={c.get('radial', float('nan')):.2f} pitch@x={c.get('pitch_deg', float('nan')):+.0f}"
                  f" v@x={c.get('speed', float('nan')):.2f} minclr={e['min_clear'] * 100:+.1f}cm touches={e['events']}"
                  + (f" first: s={f['s']:+.2f} rad={f['radial']:.2f} {f['hull']}/{f['side']} pitch={f['pitch_deg']:+.0f}"
                     f" yaw={f['yaw_err_deg']:+.0f} v={f['speed']:.2f} mode={f['mode']}" if f else "")
                  + (f" | punch={th['punch_mps']:.2f} gate={th['gate_standoff_m']:.2f} cruise={th['hoop_cruise_mps']:.2f}"
                     if th.get("punch_mps") is not None else ""))
json.dump(ALL, open("/tmp/hoop_contact.json", "w"))
