"""otter_k's pose and spin from xudrone's up camera. ROS-free (numpy, OpenCV).

Two measurements, fused by BoatTracker into the boat's position, heading and
yaw rate in the frame the hull flies (its estimator frame):

  pontoons  The Heron seen from below is two olive cylinders on a uniform
            background. Their pixels are back-projected onto the horizontal
            plane through the pontoon axes (the hull's depth below the boat
            is measured), and the two 1.2 m segments at +-0.38 m are fitted
            to them: position and heading, heading only up to a half turn
            (the outline is the same either way round). With no pontoon end
            in view the position along the pontoons is not observed; the fit
            returns that as missing information, not as a number.
  tags      Deck tag 10 and the stern tags 11/12 (36h11) give the full pose by
            PnP on their corners when they decode.

Camera: up_camera on the hull crown, 0.13 m above base_link, looking up.
Optical (x right, y down, z out) = (-left, forward, up) of the hull. Checked
against Gazebo on episode 07 of interstellar_docking_20261205: 97 % of the
projected pontoon centre-line samples fall on pontoon pixels.
"""
from __future__ import annotations

import math

import numpy as np

FX_DEFAULT = 205.4696          # 640 px across 2.0 rad
CX_DEFAULT = 320.0
CY_DEFAULT = 240.0
WIDTH, HEIGHT = 640, 480
CAM_MOUNT = (0.0, 0.0, 0.13)

# Heron (model/heron/model.sdf), body frame x forward, y left, z up.
PONTOON_Y = 0.38
PONTOON_HALF_LEN = 0.60
PONTOON_Z = 0.14
TAG_SIZE = {10: 0.40, 11: 0.14, 12: 0.14}

# Pontoon fit.
FIT_STEP_PX = 3                # pixel grid the mask is sampled on
FIT_MIN_POINTS = 60
FIT_ITERS = 10
FIT_HUBER_M = 0.08
FIT_INLIER_M = 0.18
FIT_SIGMA_MIN_M = 0.03
FIT_N_EFF = 30.0               # neighbouring pixels are not independent
FIT_MAX_RANGE_M = 6.0          # beyond this a pixel is a few cm of plane
FIT_MAX_POINTS = 500           # a fit uses at most this many plane points (even stride)
GLOBAL_MAX_POINTS = 250

# Tracker.
Q_POS = 0.03 ** 2              # m^2/s: boat drift plus the estimator's drift under it
Q_YAW = math.radians(1.0) ** 2
Q_OMEGA = math.radians(0.5) ** 2   # (rad/s)^2 per s: the spin rate is nearly constant
GATE_CHI2 = 16.0


def wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def quat_matrix(q):
    """Rotation matrix (body -> world) of q = (w, x, y, z)."""
    w, x, y, z = (float(v) for v in q[:4])
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def yaw_matrix(psi):
    c, s = math.cos(psi), math.sin(psi)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def heading_quat(psi):
    return (math.cos(0.5 * psi), 0.0, 0.0, math.sin(0.5 * psi))


class UpCamera:
    def __init__(self, fx=FX_DEFAULT, fy=None, cx=CX_DEFAULT, cy=CY_DEFAULT, mount=CAM_MOUNT,
                 width=WIDTH, height=HEIGHT):
        self.fx, self.fy = float(fx), float(fy if fy is not None else fx)
        self.cx, self.cy = float(cx), float(cy)
        self.mount = np.asarray(mount, float)
        self.width, self.height = int(width), int(height)

    def set_intrinsics(self, k):
        if len(k) >= 6 and k[0] > 1.0 and k[4] > 1.0:
            self.fx, self.fy, self.cx, self.cy = float(k[0]), float(k[4]), float(k[2]), float(k[5])

    @property
    def K(self):
        return np.array([[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]])

    @staticmethod
    def body_to_opt_matrix():
        # opt = M @ (body - mount): x = -left, y = forward, z = up
        return np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])

    def project(self, pts_world, hull_pos, hull_R):
        """Pixels (N x 2) and in-front flags of world points."""
        P = np.atleast_2d(np.asarray(pts_world, float))
        body = (hull_R.T @ (P - np.asarray(hull_pos, float)).T).T - self.mount
        opt = (self.body_to_opt_matrix() @ body.T).T
        ok = opt[:, 2] > 0.02
        z = np.where(ok, opt[:, 2], 1.0)
        return np.stack([self.fx * opt[:, 0] / z + self.cx, self.fy * opt[:, 1] / z + self.cy], 1), ok

    def backproject(self, px, hull_pos, hull_R, plane_z):
        """World xy (N x 2) where pixel rays meet the plane z = plane_z, and valid flags."""
        px = np.atleast_2d(np.asarray(px, float))
        opt = np.stack([(px[:, 0] - self.cx) / self.fx, (px[:, 1] - self.cy) / self.fy,
                        np.ones(len(px))], 1)
        body = (self.body_to_opt_matrix().T @ opt.T).T
        ray = (hull_R @ body.T).T
        origin = np.asarray(hull_pos, float) + hull_R @ self.mount
        dz = float(plane_z) - origin[2]
        ok = ray[:, 2] * dz > 1e-6
        s = np.where(ok, dz / np.where(ok, ray[:, 2], 1.0), 0.0)
        xy = origin[:2] + ray[:, :2] * s[:, None]
        ok &= np.hypot(xy[:, 0] - origin[0], xy[:, 1] - origin[1]) < FIT_MAX_RANGE_M
        return xy, ok


def pontoon_mask(img_bgr):
    """Olive pontoon pixels (the background is pale blue, the deck grey, the tags black/white)."""
    img = np.asarray(img_bgr)
    b = img[:, :, 0].astype(np.int16)
    g = img[:, :, 1].astype(np.int16)
    r = img[:, :, 2].astype(np.int16)
    return (r > 60) & (g > 50) & (b < 70) & (r - b > 40) & (np.abs(r - g) < 60)


def pontoon_pixels(img_bgr, step=FIT_STEP_PX):
    m = pontoon_mask(img_bgr)[::step, ::step]
    v, u = np.nonzero(m)
    return np.stack([u * step + 0.5 * step, v * step + 0.5 * step], 1).astype(float)


def _residuals(xy, c, psi):
    """Point-to-pontoon-segment residuals (N x 2, boat frame) and their Jacobian (N x 2 x 3)."""
    cs, sn = math.cos(psi), math.sin(psi)
    p = xy - c
    dx = cs * p[:, 0] + sn * p[:, 1]
    dy = -sn * p[:, 0] + cs * p[:, 1]
    side = np.where(dy >= 0.0, 1.0, -1.0)
    over = np.abs(dx) > PONTOON_HALF_LEN
    ex = np.where(over, dx - np.sign(dx) * PONTOON_HALF_LEN, 0.0)
    ey = dy - side * PONTOON_Y
    r = np.stack([ex, ey], 1)
    # d(dx, dy)/d(cx, cy, psi)
    J = np.zeros((len(xy), 2, 3))
    J[:, 0, 0], J[:, 0, 1], J[:, 0, 2] = -cs, -sn, dy
    J[:, 1, 0], J[:, 1, 1], J[:, 1, 2] = sn, -cs, -dx
    J[:, 0, :] *= over[:, None]
    return r, J


def fit_pontoons(xy, seed, iters=FIT_ITERS):
    """Fit the two pontoon segments to plane points near the seed (x, y, psi).

    Returns {x, y, psi, info (3 x 3 information of the measurement), n, rms,
    ends (pontoon end in view)} or None. The heading is the seed's branch of
    the half-turn ambiguity.
    """
    xy = np.asarray(xy, float)
    if len(xy) < FIT_MIN_POINTS:
        return None
    n_all = len(xy)
    xy = _thin(xy, FIT_MAX_POINTS)
    c = np.array(seed[:2], float)
    psi = float(seed[2])
    w = np.ones(len(xy))
    for _ in range(iters):
        r, J = _residuals(xy, c, psi)
        e = np.hypot(r[:, 0], r[:, 1])
        w = np.where(e <= FIT_HUBER_M, 1.0, FIT_HUBER_M / np.maximum(e, 1e-9))
        w = np.where(e > 3.0 * FIT_INLIER_M, 0.0, w)
        H = np.einsum("n,nij,nik->jk", w, J, J)
        g = np.einsum("n,nij,ni->j", w, J, r)
        H_d = H + np.diag([1e-3, 1e-3, 1e-3])
        step = -np.linalg.solve(H_d, g)
        step[:2] = np.clip(step[:2], -0.3, 0.3)
        step[2] = float(np.clip(step[2], -0.3, 0.3))
        c = c + step[:2]
        psi = wrap_pi(psi + step[2])
        if np.max(np.abs(step)) < 1e-4:
            break
    r, J = _residuals(xy, c, psi)
    e = np.hypot(r[:, 0], r[:, 1])
    inl = e < FIT_INLIER_M
    n = int(inl.sum())
    if n < min(FIT_MIN_POINTS, len(xy)):
        return None
    n = int(round(n * n_all / len(xy)))
    rms = float(np.sqrt(np.mean(e[inl] ** 2)))
    sigma = max(FIT_SIGMA_MIN_M, rms)
    H = np.einsum("nij,nik->jk", J[inl], J[inl])
    info = H / (sigma * sigma) * (FIT_N_EFF / max(float(n), FIT_N_EFF))
    # Both pontoons in view pins the lateral position; one alone leaves the
    # +-0.38 m choice to the seed, which the fit cannot check.
    _cs, _sn = math.cos(psi), math.sin(psi)
    dy = -_sn * (xy[inl, 0] - c[0]) + _cs * (xy[inl, 1] - c[1])
    both = bool((dy > 0).sum() >= 10 and (dy < 0).sum() >= 10)
    dx = _cs * (xy[inl, 0] - c[0]) + _sn * (xy[inl, 1] - c[1])
    ends = bool(np.any(np.abs(dx) > PONTOON_HALF_LEN - 0.08))
    return {"x": float(c[0]), "y": float(c[1]), "psi": psi, "info": info, "n": n, "rms": rms,
            "both": both, "ends": ends}


def _cost(xy, fit):
    r, _J = _residuals(xy, np.array([fit["x"], fit["y"]]), fit["psi"])
    e = np.hypot(r[:, 0], r[:, 1])
    return float(np.sum(np.where(e <= FIT_HUBER_M, 0.5 * e * e,
                                 FIT_HUBER_M * (np.minimum(e, 3 * FIT_INLIER_M) - 0.5 * FIT_HUBER_M))))


def fit_pontoons_global(xy, starts=12):
    """Fit with no prior: start from the point centroid at `starts` headings over a half turn."""
    xy = np.asarray(xy, float)
    if len(xy) < FIT_MIN_POINTS:
        return None
    few = _thin(xy, GLOBAL_MAX_POINTS)
    c = few.mean(0)
    best, best_cost = None, None
    for k in range(starts):
        fit = fit_pontoons(few, (c[0], c[1], math.pi * k / starts), iters=8)
        if fit is None:
            continue
        cost = _cost(few, fit)
        if best is None or cost < best_cost:
            best, best_cost = fit, cost
    if best is None:
        return None
    return fit_pontoons(xy, (best["x"], best["y"], best["psi"]))


def _thin(xy, n):
    if len(xy) <= n:
        return xy
    return xy[np.linspace(0, len(xy) - 1, n).astype(int)]


def plane_points(img_bgr, cam, hull_pos, hull_R, boat_z):
    px = pontoon_pixels(img_bgr)
    if len(px) < FIT_MIN_POINTS:
        return None
    xy, ok = cam.backproject(px, hull_pos, hull_R, float(boat_z) + PONTOON_Z)
    return xy[ok]


def measure_pontoons(img_bgr, cam, hull_pos, hull_R, boat_z, seed=None):
    """Pontoon fit from one up-camera frame, in the frame hull_pos is in (global if no seed)."""
    xy = plane_points(img_bgr, cam, hull_pos, hull_R, boat_z)
    if xy is None:
        return None
    return fit_pontoons(xy, seed) if seed is not None else fit_pontoons_global(xy)


# ---- tags ------------------------------------------------------------------
def _tag_corners(tag_id, order):
    """Body-frame corners of a boat tag in the detector's corner order."""
    s = 0.5 * TAG_SIZE[tag_id]
    if tag_id == 10:          # under the deck, facing down
        base = [(s, -s), (-s, -s), (-s, s), (s, s)]
        pts = [(0.0 + a, 0.0 + b, 0.254) for a, b in base]
    else:                     # stern plates, facing aft
        y0 = PONTOON_Y if tag_id == 11 else -PONTOON_Y
        base = [(s, -s), (-s, -s), (-s, s), (s, s)]
        pts = [(-0.606, y0 + a, 0.14 + b) for a, b in base]
    flip, rot = order
    if flip:
        pts = [pts[0], pts[3], pts[2], pts[1]]
    return np.array(pts[rot:] + pts[:rot], float)


# apriltag_ros corner order against the corners above (flip, rotation), checked
# per tag against Gazebo (spin_vision_offline.py --tag-order); tag 10 sits a
# half turn round from the stern plates.
TAG_ORDER = (False, 2)
TAG_MAX_TILT_DEG = 25.0        # the boat floats level: a tag pose tilted more is the wrong minimum
TAG_MAX_REPROJ_PX = 4.0
TAG_TILT_PENALTY_PX = 20.0


def measure_tags(dets, cam, hull_pos, hull_R, order=None):
    """Boat pose from decoded tag corners: {x, y, z, psi, ids, info} or None.

    dets: [(tag_id, [[u, v] x 4])] in apriltag_ros corner order.
    """
    import cv2

    order = TAG_ORDER if order is None else order
    obj, img = [], []
    ids = []
    for tag_id, corners in dets:
        tag_id = int(tag_id)
        if tag_id not in TAG_SIZE or len(corners) != 4:
            continue
        side = np.mean([math.dist(corners[i], corners[(i + 1) % 4]) for i in range(4)])
        if side < 12.0:
            continue
        obj.append(_tag_corners(tag_id, order))
        img.append(np.asarray(corners, float))
        ids.append(tag_id)
    if not obj:
        return None
    obj = np.concatenate(obj)
    img = np.concatenate(img)
    # Planar PnP has two minima, and IPPE can return NaN or the wrong one on
    # some views (and on exact, noise-free corners). Keep the candidate that
    # reprojects best, preferring a level boat when the two reproject alike.
    M = cam.body_to_opt_matrix()
    best = None
    flags = (cv2.SOLVEPNP_IPPE, cv2.SOLVEPNP_SQPNP) if len(ids) == 1 else (cv2.SOLVEPNP_ITERATIVE, cv2.SOLVEPNP_SQPNP)
    for flag in flags:
        try:
            n_sol, rvecs, tvecs, _ = cv2.solvePnPGeneric(obj, img, cam.K, None, flags=flag)
        except cv2.error:
            continue
        for rv, tv in zip(rvecs[:n_sol], tvecs[:n_sol]):
            if not (np.all(np.isfinite(rv)) and np.all(np.isfinite(tv))) or float(tv.ravel()[2]) <= 0.0:
                continue
            proj, _ = cv2.projectPoints(obj, rv, tv, cam.K, None)
            e = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, 1))))
            R_wb = hull_R @ (M.T @ cv2.Rodrigues(rv)[0])     # boat -> world
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, R_wb[2, 2]))))
            score = e + (TAG_TILT_PENALTY_PX if tilt > TAG_MAX_TILT_DEG else 0.0)
            if best is None or score < best[0]:
                best = (score, e, tilt, R_wb, tv, proj.reshape(-1, 2))
    if best is None:
        return None
    _score, err, tilt, R_wb, tvec, proj_px = best
    t_hb = M.T @ tvec.ravel() + cam.mount   # boat origin in hull body
    pos = np.asarray(hull_pos, float) + hull_R @ t_hb
    if not (np.all(np.isfinite(R_wb)) and np.all(np.isfinite(pos))):
        return None
    psi = math.atan2(R_wb[1, 0], R_wb[0, 0])
    rng = float(np.linalg.norm(tvec))
    if tilt > TAG_MAX_TILT_DEG or err > TAG_MAX_REPROJ_PX:
        return None
    sig_p = max(0.03, 0.02 * rng * rng)
    sig_psi = math.radians(3.0) * max(1.0, rng)
    info = np.diag([1.0 / sig_p ** 2, 1.0 / sig_p ** 2, 1.0 / sig_psi ** 2])
    return {"x": float(pos[0]), "y": float(pos[1]), "z": float(pos[2]), "psi": psi,
            "ids": ids, "info": info, "range": rng, "reproj_px": err, "tilt_deg": tilt,
            "corners_px": img, "model_px": proj_px}


# ---- tracker -----------------------------------------------------------------
class BoatTracker:
    """Kalman filter on the boat's (x, y, heading, yaw rate) with a constant-rate model.

    x, y are in the hull's estimator frame. Pontoon fits update heading on
    the branch nearest the prediction; tags fix the branch.
    """

    def __init__(self):
        self.x = None
        self.P = None
        self.t = None
        self.last_fix = None            # time of the last accepted vision update
        self.counts = {"pontoons": 0, "tags": 0, "rejected": 0, "prior": 0}
        self.branch_known = False

    @property
    def ready(self):
        return self.x is not None

    def init(self, t, x, y, psi, omega=0.0, sig_pos=0.5, sig_psi=math.radians(20.0),
             sig_omega=math.radians(5.0)):
        self.x = np.array([x, y, wrap_pi(psi), omega], float)
        self.P = np.diag([sig_pos ** 2, sig_pos ** 2, sig_psi ** 2, sig_omega ** 2])
        self.t = float(t)

    def predict(self, t):
        if self.x is None:
            return
        dt = float(t) - self.t
        if dt <= 0.0:
            return
        F = np.eye(4)
        F[2, 3] = dt
        self.x = F @ self.x
        self.x[2] = wrap_pi(self.x[2])
        Q = np.diag([Q_POS * dt, Q_POS * dt, Q_YAW * dt + Q_OMEGA * dt ** 3 / 3.0, Q_OMEGA * dt])
        Q[2, 3] = Q[3, 2] = Q_OMEGA * dt * dt / 2.0
        self.P = F @ self.P @ F.T + Q
        self.t = float(t)

    def state_at(self, t):
        """(x, y, psi, omega) predicted to t without changing the filter."""
        if self.x is None:
            return None
        dt = max(0.0, float(t) - self.t)
        return (float(self.x[0]), float(self.x[1]), wrap_pi(float(self.x[2] + self.x[3] * dt)),
                float(self.x[3]))

    def _update(self, t, z, info, kind):
        """Information-form update of (x, y, psi) with a possibly singular information."""
        self.predict(t)
        innov = np.array([z[0] - self.x[0], z[1] - self.x[1], wrap_pi(z[2] - self.x[2])])
        S_inv = info
        Hm = np.zeros((3, 4))
        Hm[0, 0] = Hm[1, 1] = Hm[2, 2] = 1.0
        P3 = Hm @ self.P @ Hm.T
        # Gate on the observed directions only: innovation weighted by
        # (P3 + info^-1)^-1, written so that a singular info is fine.
        A = np.eye(3) + P3 @ info
        d2 = float(innov @ info @ np.linalg.solve(A, innov))
        if d2 > GATE_CHI2:
            self.counts["rejected"] += 1
            return False
        P_inv = np.linalg.inv(self.P)
        P_new = np.linalg.inv(P_inv + Hm.T @ S_inv @ Hm)
        self.x = self.x + P_new @ Hm.T @ S_inv @ innov
        self.x[2] = wrap_pi(self.x[2])
        self.P = 0.5 * (P_new + P_new.T)
        self.last_fix = float(t)
        self.counts[kind] += 1
        return True

    def update_pontoons(self, t, fit):
        psi = fit["psi"]
        if not self.branch_known:
            # The outline is symmetric: take the branch nearest the prior heading.
            pred = self.state_at(t)[2]
            if abs(wrap_pi(psi - pred)) > 0.5 * math.pi:
                psi = wrap_pi(psi + math.pi)
        return self._update(t, (fit["x"], fit["y"], psi), fit["info"], "pontoons")

    def update_tags(self, t, meas):
        ok = self._update(t, (meas["x"], meas["y"], meas["psi"]), meas["info"], "tags")
        if ok:
            self.branch_known = True
        return ok

    def update_prior(self, t, x, y, psi, sig_pos=1.0, sig_psi=math.radians(30.0)):
        """A weak boat pose from outside the camera (boat telemetry), used before vision locks."""
        info = np.diag([1.0 / sig_pos ** 2, 1.0 / sig_pos ** 2, 1.0 / sig_psi ** 2])
        self.predict(t)
        innov = np.array([x - self.x[0], y - self.x[1], wrap_pi(psi - self.x[2])])
        Hm = np.zeros((3, 4))
        Hm[0, 0] = Hm[1, 1] = Hm[2, 2] = 1.0
        P_new = np.linalg.inv(np.linalg.inv(self.P) + Hm.T @ info @ Hm)
        self.x = self.x + P_new @ Hm.T @ info @ innov
        self.x[2] = wrap_pi(self.x[2])
        self.P = 0.5 * (P_new + P_new.T)
        self.counts["prior"] += 1

    def age(self, t):
        return None if self.last_fix is None else float(t) - self.last_fix

    def sigma(self):
        if self.P is None:
            return None
        return (math.sqrt(max(self.P[0, 0], self.P[1, 1])), math.sqrt(self.P[2, 2]),
                math.sqrt(self.P[3, 3]))


# ---- frames -> boat --------------------------------------------------------------
LOST_AFTER_S = 12.0            # no vision fix this long: acquire again
PONTOON_MIN_RANGE_M = 0.75     # closer than this above the camera the outline is not a plane
PONTOON_GATE_YAW = math.radians(15.0)
REANCHOR_TAGS = 3              # tag poses the track rejected in a row, agreeing with each other
REANCHOR_WINDOW_S = 2.0
REANCHOR_AGREE = math.radians(10.0)
LOST_SIGMA_YAW = math.radians(25.0)
ACQUIRE_MAX_RMS_M = 0.12       # a global fit good enough to start a track on (0.24 m wide pontoons)
ACQUIRE_MIN_POINTS = 150
HUD_POINTS = 90                # plane points kept from the last fit for the HUD


class VisionBoat:
    """Up-camera frames (and decoded tags) -> boat pose and spin in the hull's frame.

    hint() takes the boat's own telemetry (position, heading). It starts a
    track and picks which way round the pontoon outline is; it is never
    fused once the camera has a track.
    """

    def __init__(self, cam=None, boat_z=None):
        self.cam = cam or UpCamera()
        self.boat_z = boat_z
        self.trk = BoatTracker()
        self._hint = None
        self.acquired = 0
        self.reanchored = 0
        self.frames = 0
        self.fits = 0
        self.near = 0
        self._tag_rejects = []          # (t, x, y, psi) the track would not take
        # Last measurements, for the HUD: {t, xy (plane points, thinned), fit, used}
        # and {t, meas, used}; used is the update's outcome ('P', 'T', 'A', 'gated', 'rejected').
        self.last_fit = None
        self.last_tag = None

    def _keep_fit(self, t, xy, fit, used):
        self.last_fit = {"t": float(t), "xy": _thin(xy, HUD_POINTS) if xy is not None else None,
                         "fit": fit, "used": used}

    def hint(self, t, x, y, psi):
        self._hint = (float(t), float(x), float(y), float(psi))

    def locked(self, t):
        if not self.trk.ready or self.trk.last_fix is None:
            return False
        sig = self.trk.sigma()
        return self.trk.age(t) <= LOST_AFTER_S and sig[1] <= LOST_SIGMA_YAW

    def _branch(self, psi):
        if self._hint is None:
            return psi
        return psi if abs(wrap_pi(psi - self._hint[3])) <= 0.5 * math.pi else wrap_pi(psi + math.pi)

    def tags(self, t, dets, hull_pos, hull_R):
        """Fold one frame's decoded tags in: 'T' (update), 'A' (started the track) or ''."""
        meas = measure_tags(dets, self.cam, hull_pos, hull_R) if dets else None
        if meas is None:
            return ""
        self.last_tag = {"t": float(t), "meas": meas, "used": "rejected"}
        if self.locked(t):
            if self.trk.update_tags(t, meas):
                self._tag_rejects = []
                self.last_tag["used"] = "T"
                return "T"
            # Tags are the absolute measurement: several in a row that agree with
            # each other and not with the track mean the track has drifted.
            self._tag_rejects = [r for r in self._tag_rejects if t - r[0] <= REANCHOR_WINDOW_S]
            self._tag_rejects.append((float(t), meas["x"], meas["y"], meas["psi"]))
            rs = self._tag_rejects
            last = rs[-1]
            agree = all(abs(wrap_pi(r[3] - last[3])) <= REANCHOR_AGREE
                        and math.hypot(r[1] - last[1], r[2] - last[2]) <= 0.2 for r in rs)
            if len(rs) < REANCHOR_TAGS or not agree:
                return ""
            self._tag_rejects = []
            self.reanchored += 1
        omega = float(self.trk.x[3]) if self.trk.ready else 0.0
        self.trk.init(t, meas["x"], meas["y"], meas["psi"], omega,
                      sig_pos=0.1, sig_psi=math.radians(5.0), sig_omega=math.radians(8.0))
        self.trk.branch_known = True
        self.trk.last_fix = float(t)
        self.acquired += 1
        self.last_tag["used"] = "A"
        return "A"

    def frame(self, t, img_bgr, hull_pos, hull_R):
        """Fold one image in: 'P' (pontoon update), 'A' (started the track) or ''."""
        self.frames += 1
        if self.boat_z is None or img_bgr is None:
            return ""
        if float(self.boat_z) + PONTOON_Z - (float(hull_pos[2]) + float(self.cam.mount[2])) < PONTOON_MIN_RANGE_M:
            self.near += 1
            return ""
        if not self.locked(t):
            if self._hint is None:
                return ""
            xy = plane_points(img_bgr, self.cam, hull_pos, hull_R, self.boat_z)
            fit = fit_pontoons_global(xy) if xy is not None else None
            if (fit is not None and fit["both"] and fit["n"] >= ACQUIRE_MIN_POINTS
                    and fit["rms"] <= ACQUIRE_MAX_RMS_M):
                omega = float(self.trk.x[3]) if self.trk.ready else 0.0
                self.trk.init(t, fit["x"], fit["y"], self._branch(fit["psi"]), omega,
                              sig_pos=0.15, sig_psi=math.radians(8.0), sig_omega=math.radians(8.0))
                self.trk.branch_known = False
                self.trk.last_fix = float(t)
                self.acquired += 1
                self.fits += 1
                self._keep_fit(t, xy, fit, "A")
                return "A"
            if fit is not None:
                self._keep_fit(t, xy, fit, "rejected")
            return ""
        xy = plane_points(img_bgr, self.cam, hull_pos, hull_R, self.boat_z)
        fit = fit_pontoons(xy, self.trk.state_at(t)[:3]) if xy is not None else None
        if fit is None:
            return ""
        self.fits += 1
        if abs(wrap_pi(fit["psi"] - self.trk.state_at(t)[2])) > PONTOON_GATE_YAW and \
                abs(wrap_pi(fit["psi"] + math.pi - self.trk.state_at(t)[2])) > PONTOON_GATE_YAW:
            self.trk.counts["rejected"] += 1
            self._keep_fit(t, xy, fit, "gated")
            return ""
        used = "P" if self.trk.update_pontoons(t, fit) else ""
        self._keep_fit(t, xy, fit, used or "rejected")
        return used

    def pose(self, t):
        """((x, y, z), quaternion, yaw rate) predicted to t, or None without a track."""
        if not self.locked(t):
            return None
        x, y, psi, om = self.trk.state_at(t)
        return (x, y, float(self.boat_z)), heading_quat(psi), om
