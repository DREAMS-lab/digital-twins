#!/usr/bin/env python3
"""spin_vision and spin_dock_qp on synthetic up-camera views. ROS-free."""
from __future__ import annotations

import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import spin_vision as sv  # noqa: E402

OLIVE_BGR = (30, 100, 110)
SKY_BGR = (240, 216, 196)


def render(cam, hull_pos, hull_R, boat_pos, psi):
    """Paint the two pontoons (sampled cylinder surfaces) into a sky-coloured frame."""
    import cv2

    img = np.zeros((cam.height, cam.width, 3), np.uint8)
    img[:] = SKY_BGR
    Rb = sv.yaw_matrix(psi)
    xs = np.linspace(-sv.PONTOON_HALF_LEN, sv.PONTOON_HALF_LEN, 160)
    th = np.linspace(0.0, 2.0 * math.pi, 48, endpoint=False)
    for y0 in (sv.PONTOON_Y, -sv.PONTOON_Y):
        X, T = np.meshgrid(xs, th)
        body = np.stack([X.ravel(), y0 + 0.12 * np.cos(T.ravel()), sv.PONTOON_Z + 0.12 * np.sin(T.ravel())], 1)
        world = (Rb @ body.T).T + np.asarray(boat_pos)
        px, ok = cam.project(world, hull_pos, hull_R)
        for u, v in px[ok].astype(int):
            if 0 <= u < cam.width and 0 <= v < cam.height:
                cv2.circle(img, (int(u), int(v)), 2, OLIVE_BGR, -1)
    return img


def tag_dets(cam, hull_pos, hull_R, boat_pos, psi, tag_id=10):
    Rb = sv.yaw_matrix(psi)
    corners = sv._tag_corners(tag_id, sv.TAG_ORDER)
    world = (Rb @ corners.T).T + np.asarray(boat_pos)
    px, ok = cam.project(world, hull_pos, hull_R)
    assert ok.all()
    return [(tag_id, px.tolist())]


def main():
    cam = sv.UpCamera()
    boat = np.array([0.0, 0.0, -0.14])
    hull_R = sv.yaw_matrix(0.3)

    # Pontoon fit from a rendered frame: hull 1.0 m below, 0.5 m off to the side.
    hull = np.array([0.3, -0.5, -1.14])
    psi = 0.7
    img = render(cam, hull, hull_R, boat, psi)
    fit = sv.measure_pontoons(img, cam, hull, hull_R, boat[2], seed=(0.15, 0.1, psi + 0.15))
    assert fit is not None and fit["both"], fit
    assert math.hypot(fit["x"] - boat[0], fit["y"] - boat[1]) < 0.06, fit
    assert abs(sv.wrap_pi(fit["psi"] - psi)) < math.radians(3.0), math.degrees(fit["psi"])
    # The outline is the same either way round: a global fit lands on psi or psi + pi.
    g = sv.measure_pontoons(img, cam, hull, hull_R, boat[2])
    assert g is not None
    d = abs(sv.wrap_pi(g["psi"] - psi))
    assert min(d, math.pi - d) < math.radians(3.0), math.degrees(g["psi"])
    # Without a pontoon end in view, the position along the pontoons carries little information.
    near = np.array([0.0, -0.38, -0.45])
    img2 = render(cam, near, sv.yaw_matrix(0.0), boat, 0.0)
    f2 = sv.measure_pontoons(img2, cam, near, sv.yaw_matrix(0.0), boat[2], seed=(0.0, 0.0, 0.0))
    if f2 is not None and not f2["ends"]:
        w, v = np.linalg.eigh(f2["info"][:2, :2])
        along = abs(v[0, np.argmin(w)])
        assert along > 0.9, (w, v)

    # Tag 10: PnP on projected corners gives the boat pose back (and checks
    # TAG_ORDER against the camera model).
    hull_t = np.array([0.2, 0.1, -0.9])
    dets = tag_dets(cam, hull_t, hull_R, boat, psi)
    m = sv.measure_tags(dets, cam, hull_t, hull_R)
    assert m is not None
    assert math.hypot(m["x"] - boat[0], m["y"] - boat[1]) < 0.02, m
    assert abs(sv.wrap_pi(m["psi"] - psi)) < math.radians(1.0), m

    # Tracker: constant spin, noisy half-turn-ambiguous headings, recovers the rate.
    rng = np.random.default_rng(1)
    trk = sv.BoatTracker()
    om = math.radians(-10.0)
    trk.init(0.0, 0.1, -0.1, 0.05, 0.0, sig_pos=0.15, sig_psi=0.14, sig_omega=0.14)
    trk.last_fix = 0.0
    for k in range(1, 120):
        t = k / 9.0
        z_psi = sv.wrap_pi(om * t + rng.normal(0, math.radians(2.5)) + (math.pi if k % 3 == 0 else 0.0))
        fit = {"x": rng.normal(0, 0.04), "y": rng.normal(0, 0.04), "psi": z_psi,
               "info": np.diag([1 / 0.04 ** 2, 1 / 0.04 ** 2, 1 / math.radians(2.5) ** 2])}
        trk.update_pontoons(t, fit)
    x, y, p_est, w_est = trk.state_at(119 / 9.0)
    assert abs(math.degrees(w_est - om)) < 1.0, math.degrees(w_est)
    assert abs(sv.wrap_pi(p_est - om * 119 / 9.0)) < math.radians(4.0)

    # VisionBoat: no track before a frame, a track after one, telemetry picks the branch.
    vb = sv.VisionBoat(cam, boat_z=boat[2])
    assert vb.pose(0.0) is None
    vb.hint(0.0, 0.3, 0.3, psi + 0.4)
    assert vb.frame(0.0, img, hull, hull_R) == "A"
    pos, q, _om = vb.pose(0.05)
    assert abs(sv.wrap_pi(2.0 * math.atan2(q[3], q[0]) - psi)) < math.radians(4.0)
    assert vb.frame(0.11, img, hull, hull_R) == "P"
    assert vb.last_fit["used"] == "P" and len(vb.last_fit["xy"]) <= sv.HUD_POINTS
    assert vb.tags(0.12, dets, hull_t, hull_R) in ("T", "")
    assert vb.last_tag["meas"]["model_px"].shape == (4, 2)
    print("spin_vision ok")

    qp = qp_checks()
    hud_checks(cam, img, hull, hull_R, vb, qp)


def hud_checks(cam, img, hull, hull_R, vb, qp):
    """spin_dock_hud draws on every camera, with and without the QP and the camera."""
    import spin_dock_hud as hud
    from spin_dock_qp import TUBE_P_XY, TUBE_R_XY, tube_use, view_tangents

    # The tube's widest point in position is its radius, reached with e_dot = -P01/P11 e;
    # the view bound use is 1 on the bound.
    r = TUBE_R_XY
    xy, z = tube_use((r, 0.0, 0.0), (-TUBE_P_XY[0][1] / TUBE_P_XY[1][1] * r, 0.0, 0.0))
    assert abs(xy - 1.0) < 0.01 and z == 0.0, xy
    ax, _ay = view_tangents()
    u = hud.view_use([(0.0, 0.0, -1.13)], [0.0], (0.0, ax * 1.14), 0.14)
    assert abs(u[0] - 1.0) < 1e-6, u
    g = {"stage": "match", "point": tuple(hull), "vel": (0.0, 0.0, 0.0),
         "cone": {"range": 1.2, "lateral": 1.0, "yaw": 0.1, "tilt": 0.2, "weld": False}, "qp": None}
    if qp is not None:
        n = qp.n
        out = qp.solve(tuple(hull), (0.0, 0.0, 0.0), [(tuple(hull), (0.0, 0.0, 0.0))] * (n + 1), (0.0, 0.0),
                       0.0, [0.3] * (n + 1), [-0.4] * (n + 1))
        out["nominal"], out["ref"] = (tuple(hull), (0.0, 0.0, 0.0)), [tuple(hull)] * (n + 1)
        g["qp"] = out
    base = {"cam": cam, "nav": tuple(hull), "R": hull_R, "t": 0.12, "truth_boat": (0.0, 0.0, 0.7),
            "tube": hud.tube_of(hull, (0.05, 0.0, 0.0), g), "g": g, "cam_err": (0.03, 1.0, 0.2),
            "qp_stats": {"solves": 1, "fails": 0}, "nominal_resets": 0}
    for camera, vision in (("up", vb), ("up", None), ("front", vb)):
        frame = img.copy()
        hud.draw(frame, dict(base, camera=camera, vision=vision))
        assert (frame != img).any()
    rows, _bars = hud.build_rows(dict(base, camera="up", vision=vb))
    assert any(r[0].startswith("CAMERA TRACK") for r in rows) and any("SDP TUBE" in r[0] for r in rows)
    print("spin_dock_hud ok")


def qp_checks():
    try:
        from spin_dock_qp import UZ_MAX, SpinDockQP
    except ImportError:
        print("spin_dock_qp: osqp not importable here; QP not checked")
        return None
    from spin_dock_geom import SpinDockGuide, SpinDockParams

    qp = SpinDockQP()
    n, dt = qp.n, qp.dt
    w = math.radians(10.0)
    refs, heads, ceils = [], [], []
    for k in range(n + 1):
        a = w * k * dt
        refs.append(((1.2 * math.cos(a - math.pi / 2), 1.2 * math.sin(a - math.pi / 2), -1.0),
                     (0.21 * math.cos(a), 0.21 * math.sin(a), 0.0)))
        heads.append(a)
        ceils.append(-0.25)
    out = qp.solve((1.0, -1.5, -1.6), (0.0, 0.0, 0.0), refs, (0.0, 0.0), 0.14, heads, ceils)
    assert out is not None and out["status"] in ("solved", "solved inaccurate")
    plan = out["plan"]
    assert all(p[2] <= -0.25 + 1e-3 for p in plan[1:]), plan
    climbs = [(plan[k + 1][2] - plan[k][2]) / dt for k in range(n)]
    assert max(climbs) <= UZ_MAX + 0.02, climbs
    assert out["ms"] < 50.0, out["ms"]
    # A reference 3 m off to the side is out of view; the plan bends back toward the boat.
    far = [((3.0, 0.0, -1.0), (0.0, 0.0, 0.0)) for _ in range(n + 1)]
    out_v = qp.solve((1.0, 0.0, -1.0), (0.0, 0.0, 0.0), far, (0.0, 0.0), 0.14, [0.0] * (n + 1),
                     [-0.25] * (n + 1))
    out_nv = SpinDockQP(view=False).solve((1.0, 0.0, -1.0), (0.0, 0.0, 0.0), far, (0.0, 0.0), 0.14,
                                          [0.0] * (n + 1), [-0.25] * (n + 1))
    assert out_v["plan"][-1][1] < out_nv["plan"][-1][1] - 0.3 or \
        abs(out_v["plan"][-1][0]) < abs(out_nv["plan"][-1][0]) - 0.3, (out_v["plan"][-1], out_nv["plan"][-1])
    # The guide does not match the spin without a camera track when vision is required.
    guide = SpinDockGuide(SpinDockParams(), vision_required=True)
    q0 = (1.0, 0.0, 0.0, 0.0)
    for k in range(200):
        t = 0.05 * k
        yb = math.radians(10.0) * t
        bq = (math.cos(yb / 2), 0.0, 0.0, math.sin(yb / 2))
        g = guide.step(t, (0.0, -1.2, -1.0), q0, (0.2, 0.0, 0.0), (0.0, 0.0, 0.0), bq, vision=False)
    assert g["stage"] == "approach", g["stage"]
    assert out["iter"] > 0 and len(out["view_slack"]) == n + 1 and out["active"] <= out["n_bounds"]
    print("spin_dock_qp ok")
    return qp


if __name__ == "__main__":
    main()
