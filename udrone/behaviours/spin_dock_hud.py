"""Spin-dock overlays for the xudrone HUD: what the camera servo, the QP and the tube see. ROS-free.

run_spin_dock hands draw() to hud_overlay as the layer's ``draw`` hook. On the
up camera it draws, in the image:

  view bound     the QP's soft camera-view constraint (FOV_MARGIN of the lens) as
                 the dashed box the boat's centre must stay inside (cyan while
                 the constraint is on, red with slack)
  features       the boat's centre now (filled), where the reference hull would
                 see it (hollow), and the image error between them
  predicted      where the boat's centre will be in the image along the QP plan
                 (red where the plan leaves the view bound)
  outline        the tracked pontoons, their 2-sigma position ellipse and
                 heading wedge, Gazebo's pontoons as a grey ghost (twin only),
                 and the plane points of the last fit (red if gated out)
  tag PnP        the reprojected tag model over the detection, with its error

and on every camera a panel (vision, QP, SDP tube, weld gate) and a strip of
the QP horizon: how much of the view bound each planned step uses, and its
ceiling slack. Projection is spin_vision's, on the same hull pose the
estimator used, so the overlays sit where the fit saw them.
"""
from __future__ import annotations

import math

import numpy as np

from spin_dock_qp import (CAM_UP_M, TUBE_ALPHA, TUBE_R_XY, TUBE_R_Z, TUBE_W_XY, TUBE_W_Z,
                          tube_use, view_tangents)
from spin_vision import PONTOON_HALF_LEN, PONTOON_MIN_RANGE_M, PONTOON_Y, PONTOON_Z, yaw_matrix

# BGR
GREEN = (80, 220, 80)
AMBER = (0, 190, 255)
RED = (60, 60, 255)
ORANGE = (0, 140, 255)
WHITE = (255, 255, 255)
GREY = (150, 150, 150)
CYAN = (255, 220, 0)
MAGENTA = (255, 0, 255)
BLUE = (255, 150, 60)

FRESH_S = 0.5                 # a fit or tag older than this is not drawn
PANEL_X, PANEL_Y = 8, 172     # left column, between the compass and the dials
PANEL_STEP = 14
PANEL_SCALE = 0.37
STRIP = (166, 8, 300, 46)     # x, y, w, h of the horizon strip, top centre
WEDGE_M = 0.7
VIEW_ON_TOL = 0.03            # |use - 1| this small: the plan is on the view bound
VIEW_SLACK_M = 0.01


def _ipt(p):
    return int(max(-2000, min(4000, p[0]))), int(max(-2000, min(4000, p[1])))


def _project(cam, pts, pos, R):
    px, ok = cam.project(np.asarray(pts, float), pos, R)
    return [_ipt(p) if k else None for p, k in zip(px, ok)]


def _polyline(cv2, img, pix, color, width=1, closed=False):
    prev = None
    for p in pix:
        if p is not None and prev is not None:
            cv2.line(img, prev, p, color, width, cv2.LINE_AA)
        prev = p
    if closed and len(pix) > 2 and pix[0] is not None and pix[-1] is not None:
        cv2.line(img, pix[-1], pix[0], color, width, cv2.LINE_AA)


def _dashed_rect(cv2, img, x0, y0, x1, y1, color, dash=8):
    for (ax, ay), (bx, by) in (((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)),
                               ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))):
        n = max(1, int(math.hypot(bx - ax, by - ay) // dash))
        for i in range(0, n, 2):
            p = (int(ax + (bx - ax) * i / n), int(ay + (by - ay) * i / n))
            q = (int(ax + (bx - ax) * min(n, i + 1) / n), int(ay + (by - ay) * min(n, i + 1) / n))
            cv2.line(img, p, q, color, 1, cv2.LINE_AA)


def _label(cv2, img, text, at, color, scale=0.38):
    (tw, th), _b = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)
    at = (int(max(2, min(img.shape[1] - tw - 2, at[0]))), int(max(th + 2, min(img.shape[0] - 3, at[1]))))
    # OpenCV 5 widens glyphs with thickness, so a thick black pass would not sit under the text
    for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1)):
        cv2.putText(img, text, (at[0] + dx, at[1] + dy), cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 1,
                    cv2.LINE_AA)
    cv2.putText(img, text, at, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


def pontoon_lines(x, y, psi, z, n=10):
    """World points along the two pontoon axes (each n x 3) and the bow point."""
    R = yaw_matrix(psi)
    out = []
    for side in (PONTOON_Y, -PONTOON_Y):
        s = np.linspace(-PONTOON_HALF_LEN, PONTOON_HALF_LEN, n)
        body = np.stack([s, np.full(n, side), np.zeros(n)], 1)
        out.append((R @ body.T).T + np.array([x, y, z]))
    bow = R @ np.array([PONTOON_HALF_LEN + 0.15, 0.0, 0.0]) + np.array([x, y, z])
    return out, bow


def ellipse_points(cx, cy, cov, z, k=2.0, n=28):
    """k-sigma ellipse of a 2x2 position covariance, as world points at height z."""
    w, V = np.linalg.eigh(0.5 * (np.asarray(cov, float) + np.asarray(cov, float).T))
    w = np.sqrt(np.maximum(w, 1e-8)) * k
    a = np.linspace(0.0, 2.0 * math.pi, n, endpoint=False)
    uv = np.stack([w[0] * np.cos(a), w[1] * np.sin(a)], 1) @ V.T
    return np.column_stack([cx + uv[:, 0], cy + uv[:, 1], np.full(n, z)])


def view_use(plan, headings, boat_xy, target_z):
    """Per planned step: the largest |tangent| / bound of the boat's centre (1 = on the view bound)."""
    ax, ay = view_tangents()
    out = []
    for p, h in zip(plan, headings):
        dz = target_z - (p[2] + CAM_UP_M)
        if dz <= 1e-3:
            out.append(float("inf"))
            continue
        d = (boat_xy[0] - p[0], boat_xy[1] - p[1])
        side = abs(-math.sin(h) * d[0] + math.cos(h) * d[1]) / (ax * dz)
        fore = abs(math.cos(h) * d[0] + math.sin(h) * d[1]) / (ay * dz)
        out.append(max(side, fore))
    return out


def _bar(cv2, img, x, y, w, frac, color):
    cv2.rectangle(img, (x, y - 7), (x + w, y), (40, 40, 40), -1)
    f = max(0.0, min(1.25, frac)) / 1.25
    cv2.rectangle(img, (x, y - 7), (x + int(w * f), y), color, -1)
    xw = x + int(w / 1.25)
    cv2.line(img, (xw, y - 9), (xw, y + 1), WHITE, 1)


def _panel(cv2, img, rows, bars):
    """rows: [(text, color)]; bars: {row index: [(x offset, frac, color, width px)]}."""
    font = cv2.FONT_HERSHEY_SIMPLEX
    w = max(cv2.getTextSize(t, font, PANEL_SCALE, 1)[0][0] for t, _c in rows) + 10
    h = PANEL_STEP * len(rows) + 6
    x0, y0 = PANEL_X - 4, PANEL_Y - 12
    roi = img[max(0, y0): min(img.shape[0], y0 + h), max(0, x0): min(img.shape[1], x0 + w)]
    if roi.size:
        roi[:] = (roi * 0.35).astype(roi.dtype)
    y = PANEL_Y
    for i, (text, color) in enumerate(rows):
        cv2.putText(img, text, (PANEL_X, y), font, PANEL_SCALE, color, 1, cv2.LINE_AA)
        for dx, frac, c, bw in bars.get(i, []):
            _bar(cv2, img, PANEL_X + dx, y, bw, frac, c)
        y += PANEL_STEP


def _strip(cv2, img, qp):
    x, y, w, h = STRIP
    plan = qp["plan"]
    use = view_use(plan, qp["headings"], qp["boat_xy"], qp["target_z"])
    n = len(use)
    roi = img[y: y + h + 22, x - 4: x + w + 4]
    if roi.size:
        roi[:] = (roi * 0.35).astype(roi.dtype)
    col = w / n
    base = y + h
    for k, u in enumerate(use):
        f = 1.25 if not math.isfinite(u) else max(0.0, min(1.25, u))
        top = base - int(h * f / 1.25)
        c = view_color(u, qp["view_slack"][k]) if qp.get("view_on", True) else GREY
        x0 = int(x + k * col + 1)
        cv2.rectangle(img, (x0, top), (int(x0 + col - 2), base), c, -1)
        if qp["ceil_slack"][k] > 1e-3:
            cv2.rectangle(img, (x0, base + 3), (int(x0 + col - 2), base + 7), BLUE, -1)
    yb = base - int(h / 1.25)
    for xx in range(x, x + w, 8):
        cv2.line(img, (xx, yb), (min(x + w, xx + 4), yb), WHITE, 1)
    note = "(cyan = on it)" if qp.get("view_on", True) else "(constraint off: grey)"
    _label(cv2, img, f"QP plan {0.25 * (n - 1):g} s: use of the view box {note}", (x, base + 18), WHITE, 0.34)


def view_color(use, slack):
    """Green well inside the view bound, amber near it, cyan on it (active), red past it (slack)."""
    if slack > VIEW_SLACK_M or (math.isfinite(use) and use > 1.0 + VIEW_ON_TOL) or not math.isfinite(use):
        return RED
    if use >= 1.0 - VIEW_ON_TOL:
        return CYAN
    return GREEN if use <= 0.8 else AMBER


def view_active(qp):
    """Planned steps on the view bound (the constraint active), and steps past it."""
    use = view_use(qp["plan"], qp["headings"], qp["boat_xy"], qp["target_z"])
    on = sum(1 for k in range(1, len(use)) if view_color(use[k], qp["view_slack"][k]) == CYAN)
    past = sum(1 for k in range(1, len(use)) if view_color(use[k], qp["view_slack"][k]) == RED)
    return on, past, len(use) - 1


def build_rows(d):
    """Panel text, (rows, bars). d is run_spin_dock's HUD data (see _hud_data)."""
    g = d.get("g") or {}
    rows, bars = [], {}
    vis = d.get("vision")
    t = d.get("t")
    if vis is not None and t is not None:
        trk = vis.trk
        locked = vis.locked(t)
        age = trk.age(t)
        last = ""
        if vis.last_fit and t - vis.last_fit["t"] <= FRESH_S:
            last = f"fit {vis.last_fit['used']}"
        if vis.last_tag and t - vis.last_tag["t"] <= FRESH_S:
            last += f" tag {vis.last_tag['used']}"
        rows.append((f"CAMERA {'TRACK' if locked else 'NO TRACK'}  age "
                     f"{'-' if age is None else f'{age:.1f}'}s  {last.strip()}",
                     GREEN if locked else RED))
        sig = trk.sigma()
        if sig is not None:
            om = math.degrees(float(trk.x[3]))
            rows.append((f" boat sig {100 * sig[0]:.1f}cm {math.degrees(sig[1]):.1f}deg  "
                         f"w {om:+.1f}+-{math.degrees(sig[2]):.1f}dps", WHITE))
        f = vis.last_fit
        if f and f.get("fit") and t - f["t"] <= FRESH_S:
            ft = f["fit"]
            rows.append((f" outline n{ft['n']} rms {100 * ft['rms']:.1f}cm "
                         f"{'both' if ft['both'] else 'one'} {'ends' if ft.get('ends') else 'no ends'}",
                         GREEN if f["used"] in ("P", "A") else AMBER))
        tg = vis.last_tag
        if tg and t - tg["t"] <= FRESH_S:
            m = tg["meas"]
            rows.append((f" tag {','.join(str(i) for i in m['ids'])} PnP {m['reproj_px']:.1f}px "
                         f"r {m['range']:.2f}m tilt {m['tilt_deg']:.0f}  {tg['used']}",
                         MAGENTA if tg["used"] in ("T", "A") else AMBER))
        if d.get("cam_err") is not None:
            ce = d["cam_err"]
            rows.append((f" vs Gazebo {100 * ce[0]:.0f}cm {ce[1]:.1f}deg {ce[2]:.1f}dps (grade)", GREY))
    qp = g.get("qp")
    st = d.get("qp_stats") or {}
    if qp:
        rows.append((f"QP OSQP N{len(qp['plan']) - 1}  {qp['status']}  {qp['ms']:.1f}ms  "
                     f"it {qp['iter']}  J {qp['obj']:.1f}", CYAN))
        vs, cs = max(qp["view_slack"]), max(qp["ceil_slack"])
        on, past, n = view_active(qp)
        view = f"view box on {on}/{n} past {past}" if qp.get("view_on") and qp["view_weight"] > 1e-3 else "view off"
        rows.append((f" {view} (w {qp['view_weight']:.2f}) slack {vs:.2f}m  ceil {cs:.2f}m",
                     RED if vs > 0.05 or cs > 0.05 else CYAN if on else WHITE))
        rows.append((f" active limits {qp['active']}/{qp['n_bounds']}  fails {st.get('fails', 0)}/"
                     f"{st.get('solves', 0)}  nominal resets {d.get('nominal_resets', 0)}", WHITE))
    elif g.get("stage") in ("match", "close", "orbit"):
        rows.append(("QP off: plain reference", AMBER))
    tu = d.get("tube")
    rows.append((f"SDP TUBE (offline LMI, alpha {TUBE_ALPHA:.2f}): r {TUBE_R_XY:.2f} / {TUBE_R_Z:.2f} m", BLUE))
    rows.append((f" for |w| <= {TUBE_W_XY:.2f} / {TUBE_W_Z:.2f} m/s2 (p95 flown)", GREY))
    if tu is not None:
        xy, z = tu
        inside = xy <= 1.0 and z <= 1.0
        rows.append((f" error x'Px (1 = wall)  xy {xy:4.2f}  z {z:4.2f}  {'INSIDE' if inside else 'OUTSIDE'}",
                     GREEN if inside else RED))
        rows.append(("  xy", GREY))
        bars[len(rows) - 1] = [(30, xy, GREEN if xy <= 1.0 else RED, 96),
                               (150, z, GREEN if z <= 1.0 else RED, 96)]
        rows[-1] = ("  xy" + " " * 28 + "z", GREY)
    c = g.get("cone")
    if c:
        rows.append((f"{'WELD GATE' if c['weld'] else 'gate'}  range {c['range']:.2f}  lat {c['lateral']:.2f}  "
                     f"yaw {math.degrees(c['yaw']):+.0f}  tilt {math.degrees(c['tilt']):.0f}",
                     WHITE if c["weld"] else AMBER))
    return rows, bars


def draw(img, d):
    """Draw the spin-dock layers into a BGR image. d: run_spin_dock._hud_data()."""
    import cv2

    g = d.get("g") or {}
    qp = g.get("qp")
    cam = d.get("cam")
    up = d.get("camera") == "up" and cam is not None and d.get("nav") is not None
    if up:
        pos, R = np.asarray(d["nav"], float), np.asarray(d["R"], float)
        # QP view bound: |tangent| <= (ax, ay) of the boat's centre.
        ax, ay = view_tangents()
        slack = qp is not None and max(qp["view_slack"]) > VIEW_SLACK_M
        on = qp is not None and qp.get("view_on")
        x0, x1 = int(cam.cx - cam.fx * ax), int(cam.cx + cam.fx * ax)
        y0, y1 = int(cam.cy - cam.fy * ay), int(cam.cy + cam.fy * ay)
        _dashed_rect(cv2, img, x0, y0, x1, y1, RED if slack else (CYAN if on else GREY))
        vis = d.get("vision")
        t = d.get("t")
        plane_z = None
        if vis is not None and vis.boat_z is not None:
            plane_z = float(vis.boat_z) + PONTOON_Z
            gap = plane_z - (pos[2] + cam.mount[2])
            if gap < PONTOON_MIN_RANGE_M:
                _label(cv2, img, f"outline {gap:.2f} m away: fits off (< {PONTOON_MIN_RANGE_M:.2f}), tags only",
                       (170, 104), AMBER, 0.4)
        # Gazebo's pontoons, grey (the twin's grade, not used to steer).
        gzb = d.get("truth_boat")
        if gzb is not None and plane_z is not None:
            segs, _bow = pontoon_lines(gzb[0], gzb[1], gzb[2], plane_z)
            for s in segs:
                _polyline(cv2, img, _project(cam, s, pos, R), GREY, 1)
        if vis is not None and t is not None and vis.trk.ready and plane_z is not None:
            x, y, psi, _om = vis.trk.state_at(t)
            locked = vis.locked(t)
            age = vis.trk.age(t) or 0.0
            col = GREEN if locked and age < 1.0 else AMBER if locked else RED
            segs, bow = pontoon_lines(x, y, psi, plane_z)
            for s in segs:
                _polyline(cv2, img, _project(cam, s, pos, R), col, 2)
            c = np.array([x, y, plane_z])
            pc, pb = _project(cam, [c, bow], pos, R)
            if pc is not None and pb is not None:
                cv2.arrowedLine(img, pc, pb, col, 1, cv2.LINE_AA, tipLength=0.15)
            P = vis.trk.P
            if P is not None:
                _polyline(cv2, img, _project(cam, ellipse_points(x, y, P[:2, :2], plane_z), pos, R),
                          col, 1, closed=True)
                s_psi = 2.0 * math.sqrt(max(P[2, 2], 0.0))
                for a in (psi - s_psi, psi + s_psi):
                    tip = c + WEDGE_M * np.array([math.cos(a), math.sin(a), 0.0])
                    pp = _project(cam, [c, tip], pos, R)
                    if pp[0] is not None and pp[1] is not None:
                        cv2.line(img, pp[0], pp[1], col, 1, cv2.LINE_AA)
            f = vis.last_fit
            if f and f.get("xy") is not None and t - f["t"] <= FRESH_S:
                fc = GREEN if f["used"] in ("P", "A") else RED
                pts = np.column_stack([f["xy"], np.full(len(f["xy"]), plane_z)])
                for p in _project(cam, pts, pos, R):
                    if p is not None:
                        cv2.circle(img, p, 1, fc, -1)
            tg = vis.last_tag
            if tg and t - tg["t"] <= FRESH_S:
                m = tg["meas"]
                mp = m.get("model_px")
                if mp is not None:
                    for k in range(0, len(mp) - 3, 4):
                        quad = [_ipt(p) for p in mp[k:k + 4]]
                        _polyline(cv2, img, quad, MAGENTA, 1, closed=True)
                    _label(cv2, img, f"PnP {m['reproj_px']:.1f}px", (_ipt(mp[0])[0] + 4, _ipt(mp[0])[1] + 14),
                           MAGENTA, 0.36)
        if qp is not None:
            target = np.array([qp["boat_xy"][0], qp["boat_xy"][1], qp["target_z"]])
            h0 = qp["headings"][0]
            # Predicted image track of the boat's centre along the plan.
            pred = []
            for k, (p, h) in enumerate(zip(qp["plan"], qp["headings"])):
                Rk = yaw_matrix(h - h0) @ R
                pred.append((_project(cam, [target], p, Rk)[0], qp["view_slack"][k] > VIEW_SLACK_M))
            _polyline(cv2, img, [p for p, _s in pred], ORANGE, 1)
            for p, s in pred:
                if p is not None:
                    cv2.circle(img, p, 2, RED if s else ORANGE, -1, cv2.LINE_AA)
            last = next((p for p, _s in reversed(pred) if p is not None), None)
            if last is not None:
                _label(cv2, img, f"+{0.25 * (len(pred) - 1):.0f}s", (last[0] + 5, last[1] + 4), ORANGE, 0.36)
            # Image-based servo error: the centre now and from the reference hull.
            now = _project(cam, [target], pos, R)[0]
            want = _project(cam, [target], qp["ref"][0], R)[0] if qp.get("ref") else None
            if want is not None:
                cv2.circle(img, want, 9, CYAN, 1, cv2.LINE_AA)
                _label(cv2, img, "desired", (want[0] + 11, want[1] - 6), CYAN, 0.36)
            if now is not None:
                cv2.circle(img, now, 5, CYAN, -1, cv2.LINE_AA)
                if want is not None:
                    cv2.arrowedLine(img, now, want, CYAN, 1, cv2.LINE_AA, tipLength=0.2)
                    du, dv = want[0] - now[0], want[1] - now[1]
                    _label(cv2, img, f"e_img ({du:+d},{dv:+d}) px", (now[0] + 8, now[1] + 16), CYAN, 0.36)
    if qp is not None:
        _strip(cv2, img, qp)
    rows, bars = build_rows(d)
    if rows:
        _panel(cv2, img, rows, bars)


def tube_of(nav, vel, g):
    """(x'Px horizontal, vertical) of the hull against the plan point it is given, or None."""
    if not g or g.get("qp") is None:
        return None
    e = [float(nav[i]) - float(g["point"][i]) for i in range(3)]
    ed = [float(vel[i]) - float(g["vel"][i]) for i in range(3)]
    return tube_use(e, ed)
