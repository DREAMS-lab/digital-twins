"""Receding-horizon reference for the spin dock: one QP per tick, solved by OSQP. ROS-free.

The guide (spin_dock_geom) says where the hull should be on its circle now and
over the next few seconds, with the boat's heading carried forward at its
measured yaw rate. This plans the hull's own path onto that reference:

  model     p[k+1] = p[k] + dt v[k],  v[k+1] = v[k] + dt/tau (u[k] - v[k])
            (u is the commanded velocity; tau is the force loop's lag)
  cost      reference position and velocity error, command off the
            reference velocity, command change, view slack
  limits    command within du of the reference velocity sideways and
            within climb/dive limits; the hull stays below a ceiling under
            the boat; and, softly, the boat stays inside the up camera's
            view - linear in the hull's position because the nose is
            locked to the boat's heading, so the camera's axes over the
            horizon are known

The first step of the plan (a short lead ahead) goes to the controller as
point / velocity / acceleration; the next tick plans again from p0, which the
guide takes from its last plan rather than the measured hull (tube MPC), so
the controller's own loop takes out what this model leaves out. Inputs are in
whatever frame the guide works in.
"""
from __future__ import annotations

import math
import time

import numpy as np

try:
    import osqp
    import scipy.sparse as sp
except ImportError:          # hosts without OSQP: the guide flies its own reference
    osqp = None
    sp = None

N_STEPS = 16
DT = 0.25
TAU_XY = 0.65
TAU_Z = 1.0
DU_XY = 0.25              # m/s: command off the reference velocity, sideways
UZ_MAX = 0.12             # m/s: the hull climbs or dives at about 0.1 m/s here
W_POS_XY = 4.0
W_POS_Z = 8.0
W_VEL = 1.0
W_U = 0.5
W_DU = 4.0
W_SLACK = 30.0            # linear + quadratic weight on leaving the view
W_CEIL = 400.0            # same, on rising through the ceiling (soft: the hull may start above it)
LEAD_STEPS = 2
CAM_UP_M = 0.13
FOV_MARGIN = 0.75         # fraction of the half-angle tangent the boat must stay inside
HFOV = 2.0
ASPECT = 480.0 / 640.0
ACTIVE_TOL = 1e-3         # m/s: a command this close to its limit counts as an active bound

# Tube around the plan: the invariant ellipsoid x' P x <= 1 of the controller's
# tracking error x = (e, e_dot) per axis group, for |w| <= TUBE_W (m/s^2,
# the 95th percentile of the unmodelled acceleration in flight). An offline
# SDP (experiments/spin_dock_tube_sdp.py, episodes 4-5 of
# interstellar_vision_20261205); recompute it if KP_POS / KV change. Holds
# only while the velocity correction is unsaturated (|e| <= 0.57 m).
TUBE_P_XY = ((1.84201, 0.63646), (0.63646, 2.33277))    # on (e, e_dot), the same for x and y
TUBE_P_Z = ((4.28900, 1.48195), (1.48195, 5.43169))
TUBE_R_XY, TUBE_R_Z = 0.774, 0.507                       # m: the tube's radius in position
TUBE_W_XY, TUBE_W_Z = 0.668, 0.438
TUBE_ALPHA = 0.546


def tube_use(e, e_dot):
    """x' P x of the tracking error (1 is the tube's wall) for (horizontal, vertical)."""
    def q(P, a, b):
        return P[0][0] * a * a + 2.0 * P[0][1] * a * b + P[1][1] * b * b
    xy = q(TUBE_P_XY, e[0], e_dot[0]) + q(TUBE_P_XY, e[1], e_dot[1])
    return xy, q(TUBE_P_Z, e[2], e_dot[2])


def view_tangents(hfov=HFOV, aspect=ASPECT, margin=FOV_MARGIN):
    """(sideways, fore-aft) tangent limits of the up camera's view.

    Image x is the hull's starboard side, image y its nose (spin_vision).
    """
    tx = math.tan(0.5 * hfov)
    return margin * tx, margin * tx * aspect


class SpinDockQP:
    def __init__(self, n=N_STEPS, dt=DT, view=True):
        if osqp is None:
            raise RuntimeError("osqp is not installed")
        self.n, self.dt = int(n), float(dt)
        self.view = bool(view)
        self.ax, self.ay = view_tangents()
        self.last = None
        self.stats = {"solves": 0, "fails": 0, "ms_max": 0.0, "slack_max": 0.0}
        nv = self.n + 1
        self.ip = lambda k, i: 3 * k + i
        self.iv = lambda k, i: 3 * nv + 3 * k + i
        self.iu = lambda k, i: 6 * nv + 3 * k + i
        self.is_ = lambda k: 6 * nv + 3 * self.n + k
        self.ic = lambda k: 6 * nv + 3 * self.n + nv + k
        self.nx = 6 * nv + 3 * self.n + 2 * nv

    def solve(self, p0, v0, refs, boat_xy, target_z, headings, ceilings, view=None, view_weight=1.0):
        """Plan from (p0, v0). refs: [(point, vel)] for k = 0..n; headings, ceilings: k = 0..n.

        view_weight scales the cost of leaving the camera's view (0 drops it).

        Returns {point, vel, acc, slack, ms, plan} or None if the solver failed.
        """
        n, dt = self.n, self.dt
        view = (self.view if view is None else bool(view)) and view_weight > 1e-3
        w_s = W_SLACK * max(0.0, float(view_weight))
        t0 = time.perf_counter()
        nx = self.nx
        P = np.zeros(nx)
        q = np.zeros(nx)
        rows, cols, vals, lo, hi = [], [], [], [], []
        r = [0]

        def con(entries, lb, ub):
            for c, v in entries:
                rows.append(r[0])
                cols.append(c)
                vals.append(v)
            lo.append(lb)
            hi.append(ub)
            r[0] += 1

        # Cost (diagonal P, plus the command-change coupling added below).
        for k in range(1, n + 1):
            pt, vl = refs[k]
            for i in range(3):
                w = W_POS_Z if i == 2 else W_POS_XY
                P[self.ip(k, i)] += 2 * w
                q[self.ip(k, i)] += -2 * w * pt[i]
                P[self.iv(k, i)] += 2 * W_VEL
                q[self.iv(k, i)] += -2 * W_VEL * vl[i]
        for k in range(n):
            vl = refs[k][1]
            for i in range(3):
                P[self.iu(k, i)] += 2 * W_U
                q[self.iu(k, i)] += -2 * W_U * vl[i]
        off_r, off_c, off_v = [], [], []
        for k in range(1, n):
            for i in range(3):
                a, b = self.iu(k - 1, i), self.iu(k, i)
                P[a] += 2 * W_DU
                P[b] += 2 * W_DU
                off_r.append(min(a, b))
                off_c.append(max(a, b))
                off_v.append(-2 * W_DU)
        for k in range(n + 1):
            P[self.is_(k)] += 2 * max(w_s, 1.0)
            q[self.is_(k)] += w_s
            P[self.ic(k)] += 2 * W_CEIL
            q[self.ic(k)] += W_CEIL

        # Dynamics.
        for i in range(3):
            con([(self.ip(0, i), 1.0)], p0[i], p0[i])
            con([(self.iv(0, i), 1.0)], v0[i], v0[i])
        for k in range(n):
            for i in range(3):
                tau = TAU_Z if i == 2 else TAU_XY
                a = dt / tau
                con([(self.ip(k + 1, i), 1.0), (self.ip(k, i), -1.0), (self.iv(k, i), -dt)], 0.0, 0.0)
                con([(self.iv(k + 1, i), 1.0), (self.iv(k, i), -(1.0 - a)), (self.iu(k, i), -a)], 0.0, 0.0)
        # Command limits.
        for k in range(n):
            vl = refs[k][1]
            for i in range(2):
                con([(self.iu(k, i), 1.0)], vl[i] - DU_XY, vl[i] + DU_XY)
            con([(self.iu(k, 2), 1.0)], -UZ_MAX, UZ_MAX)
        # Ceiling under the boat, soft.
        for k in range(n + 1):
            con([(self.ic(k), 1.0)], 0.0, np.inf)
            if k:
                con([(self.ip(k, 2), 1.0), (self.ic(k), -1.0)], -np.inf, ceilings[k])
        # View: |(t - c) . e| <= a * (t_z - c_z) + s, c = p + (0, 0, CAM_UP_M).
        for k in range(n + 1):
            con([(self.is_(k), 1.0)], 0.0, np.inf)
            if not view or k == 0:
                continue
            h = headings[k]
            ef = (math.cos(h), math.sin(h))
            el = (-math.sin(h), math.cos(h))
            up0 = target_z - CAM_UP_M
            for e, a in ((el, self.ax), (ef, self.ay)):
                for sgn in (1.0, -1.0):
                    ex, ey = sgn * e[0], sgn * e[1]
                    # (t - p).e - a (up0 - p_z) <= s
                    con([(self.ip(k, 0), -ex), (self.ip(k, 1), -ey), (self.ip(k, 2), a),
                         (self.is_(k), -1.0)],
                        -np.inf, -(boat_xy[0] * ex + boat_xy[1] * ey) + a * up0)

        Pm = sp.diags(P).tocoo()
        Pm = sp.coo_matrix((np.concatenate([Pm.data, off_v]),
                            (np.concatenate([Pm.row, off_r]), np.concatenate([Pm.col, off_c]))),
                           shape=(nx, nx)).tocsc()
        A = sp.csc_matrix((vals, (rows, cols)), shape=(r[0], nx))
        m = osqp.OSQP()
        m.setup(Pm, q, A, np.array(lo), np.array(hi), verbose=False, eps_abs=1e-4, eps_rel=1e-4,
                max_iter=4000, polishing=False, warm_starting=True)
        if self.last is not None and len(self.last) == nx:
            m.warm_start(x=self.last)
        res = m.solve()
        ms = 1000.0 * (time.perf_counter() - t0)
        self.stats["solves"] += 1
        self.stats["ms_max"] = max(self.stats["ms_max"], ms)
        ok = res.info.status in ("solved", "solved inaccurate") and res.x is not None \
            and np.all(np.isfinite(res.x))
        if not ok:
            self.stats["fails"] += 1
            self.last = None
            return None
        x = res.x
        self.last = x
        k = min(LEAD_STEPS, n - 1)
        pt = tuple(float(x[self.ip(k, i)]) for i in range(3))
        vl = tuple(float(x[self.iv(k, i)]) for i in range(3))
        vn = tuple(float(x[self.iv(k + 1, i)]) for i in range(3))
        acc = tuple((vn[i] - vl[i]) / dt for i in range(3))
        slack = float(max(x[self.is_(j)] for j in range(n + 1)))
        self.stats["slack_max"] = max(self.stats["slack_max"], slack)
        plan = [tuple(float(x[self.ip(j, i)]) for i in range(3)) for j in range(n + 1)]
        vplan = [tuple(float(x[self.iv(j, i)]) for i in range(3)) for j in range(n + 1)]
        active = 0
        for j in range(n):
            vl_j = refs[j][1]
            for i in range(2):
                active += abs(abs(x[self.iu(j, i)] - vl_j[i]) - DU_XY) < ACTIVE_TOL
            active += abs(abs(x[self.iu(j, 2)]) - UZ_MAX) < ACTIVE_TOL
        return {"point": pt, "vel": vl, "acc": acc, "slack": slack, "ms": ms, "plan": plan,
                "vplan": vplan, "status": res.info.status,
                "view_slack": [float(x[self.is_(j)]) for j in range(n + 1)],
                "ceil_slack": [float(x[self.ic(j)]) for j in range(n + 1)],
                "iter": int(res.info.iter), "obj": float(res.info.obj_val),
                "active": int(active), "n_bounds": 3 * n, "view_weight": float(view_weight),
                "view_on": bool(view), "headings": list(headings), "ceilings": list(ceilings),
                "boat_xy": tuple(boat_xy), "target_z": float(target_z)}
