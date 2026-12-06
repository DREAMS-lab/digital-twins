"""Reduced closed-loop model of xudrone under run_spin_dock. ROS-free.

A check on signs, sides and the stage machine before a Gazebo flight, not a
tuning oracle. The force law and hull direction law are copies of
UdroneHelixController._control / _hull_dir (test_spin_dock_geom.py compares the
direction law with the real one when the controller module can be imported).
The plant is a point mass with the model's body-frame drag and net buoyancy,
thrust along the nose, and a first-order attitude response. The boat turns in
place at a fixed rate with no roll or pitch.
"""
from __future__ import annotations

import math
from types import SimpleNamespace

from spin_dock_geom import DRAG_LIN, DRAG_QUAD, MASS_KG, SpinDockGuide, SpinDockParams, wrap_pi

# Copies of the controller constants (udrone_sinusoidal_controller.py).
NET_BUOYANCY_N = (13.70 - MASS_KG) * 9.81
SURGE_N_PER_UNIT = 144.0
KP_POS = 0.7
V_CORR_MAX = 0.4
KV = 1.5
KI_DEPTH = 1.0
I_DEPTH_MAX = 3.0
I_DEPTH_BAND_M = 0.5
HEAD_MIN_N = 1.5
HEAD_TURN_N = 5.5
HEAD_BEHIND_RAD = math.radians(120.0)
ELEV_KEEP = math.tan(math.radians(25.0))

DEPTH_I_PASS_N = 0.8        # run_spin_dock's cap on the depth trim under the boat
ATT_TAU_S = 0.35            # attitude response of the plant
ATT_RATE_MAX = 1.5          # rad/s


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def norm(a):
    return math.sqrt(dot(a, a))


def axes_from(yaw, elev):
    """Body x, y, z in the world for a hull with no roll; elev is nose-up."""
    cy, sy, ce, se = math.cos(yaw), math.sin(yaw), math.cos(elev), math.sin(elev)
    return (cy * ce, sy * ce, se), (-sy, cy, 0.0), (-cy * se, -sy * se, ce)


def quat_from(yaw, elev):
    """w, x, y, z for yaw then a nose-up elevation (pitch = -elev)."""
    hp, hy = -0.5 * elev, 0.5 * yaw
    return (math.cos(hy) * math.cos(hp), -math.sin(hy) * math.sin(hp),
            math.cos(hy) * math.sin(hp), math.sin(hy) * math.cos(hp))


def hull_dir(s, force, fwd, fn):
    """Copy of UdroneHelixController._hull_dir; s carries the same attributes."""
    limit = s.pitch_limit
    if limit is None and s.yaw_hold is None:
        if fn > 0.3 or s._dir is None:
            return tuple(f / fn for f in force) if fn > 1e-6 else fwd
        return s._dir
    if fn < 0.3 and s._dir is not None:
        return s._dir
    if s.yaw_hold is not None:
        head = s.yaw_hold
    else:
        head = s._head if s._head is not None else math.atan2(fwd[1], fwd[0])
        fh = math.hypot(force[0], force[1])
        if fh >= HEAD_MIN_N:
            want = math.atan2(force[1], force[0])
            if abs(wrap_pi(want - head)) <= HEAD_BEHIND_RAD or fh >= HEAD_TURN_N:
                head = want
            else:
                head = wrap_pi(want + math.pi)
    s._head = head
    hx, hy = math.cos(head), math.sin(head)
    along = force[0] * hx + force[1] * hy
    sign = 1.0 if along >= 0.0 else -1.0
    if s.elev_from_command and s._v_des_w is not None:
        cmd_along = s._v_des_w[0] * hx + s._v_des_w[1] * hy
        if cmd_along > 0.03:
            sign = 1.0
        elif cmd_along < -0.03:
            sign = -1.0
        elif s._elev_sign is not None:
            sign = s._elev_sign
    elif s._elev_sign is not None and sign != s._elev_sign \
            and abs(along) < ELEV_KEEP * abs(force[2]):
        sign = s._elev_sign
    s._elev_sign = sign
    elev = math.atan2(sign * force[2], max(abs(along), 1e-3))
    if limit is not None:
        elev = max(-limit, min(limit, elev))
    ce = math.cos(elev)
    return (hx * ce, hy * ce, math.sin(elev))


def in_view(cam, hull_pos, hull_q, boat_pos, boat_yaw_):
    """Boat (pontoon axes centre) inside the up camera's image, as spin_vision projects it."""
    from spin_vision import PONTOON_Z, quat_matrix
    c = (boat_pos[0], boat_pos[1], boat_pos[2] + PONTOON_Z)
    px, ok = cam.project([c], hull_pos, quat_matrix(hull_q))
    u, v = px[0]
    return bool(ok[0]) and 0.0 <= u < cam.width and 0.0 <= v < cam.height


def simulate(omega_boat, start=(-7.0, 0.5, -1.8), start_yaw=0.0, params=None,
             duration_s=300.0, dt=0.05, boat_z=0.0, spin_from_s=0.0, spin_until_s=None,
             z_off=0.0, vz_bias=0.0, qp=None, vision=False, seed=0,
             vis_pos_m=0.04, vis_yaw=math.radians(2.5), vis_hz=9.0):
    """Fly one spin dock. Returns (latched, guide, rows).

    z_off and vz_bias are the estimator's errors (PX4 minus Gazebo, m and
    m/s): the force law flies the estimate, the guide and the rows see the
    true pose, and the reference is handed over in the estimator's frame, as
    run_spin_dock does.

    rows: (t, x, y, z, yaw, elev, boat_yaw, stage, range, lateral, yaw_rel, tilt, slide,
           boat in the up camera's view, guide had a camera track).

    qp: a spin_dock_qp.SpinDockQP for the matched stages. vision: the guide gets
    the boat from spin_vision.BoatTracker fed only while the boat is in the
    up camera's view (noise vis_pos_m, vis_yaw, heading up to a half turn
    like the pontoon fit), and Gazebo's pose only to start the track.
    The latch closes on the first ATTACH request, as the LinkAttacher does when
    the hull is inside its gate.
    """
    import random
    guide = SpinDockGuide(params or SpinDockParams(), qp=qp, vision_required=bool(vision))
    rnd = random.Random(seed)
    cam = trk = None
    next_frame = 0.0
    if vision:
        from spin_vision import BoatTracker, UpCamera, heading_quat
        cam, trk = UpCamera(), BoatTracker()
    pos = list(start)
    vel = [0.0, 0.0, 0.0]
    yaw, elev = float(start_yaw), 0.0
    yaw_b = 0.0
    ctl = SimpleNamespace(pitch_limit=None, yaw_hold=None, _head=None, _elev_sign=None,
                          _dir=None, elev_from_command=True, _v_des_w=None)
    depth_i = 0.0
    rows = []
    latched = False
    t = 0.0
    boat_pos = (0.0, 0.0, boat_z)
    while t < duration_s:
        w_b = omega_boat if t >= spin_from_s and (spin_until_s is None or t < spin_until_s) else 0.0
        yaw_b = wrap_pi(yaw_b + w_b * dt)
        boat_q = quat_from(yaw_b, 0.0)
        q = quat_from(yaw, elev)
        fwd, left, up = axes_from(yaw, elev)
        vel_c = (vel[0], vel[1], vel[2] + vz_bias)
        pos_c = (pos[0], pos[1], pos[2] + z_off)
        seen = in_view(cam or __import__("spin_vision").UpCamera(), pos, q, boat_pos, yaw_b)
        tracked = True
        if vision:
            if seen and t >= next_frame:
                next_frame = t + 1.0 / vis_hz
                zx = boat_pos[0] + rnd.gauss(0.0, vis_pos_m)
                zy = boat_pos[1] + rnd.gauss(0.0, vis_pos_m)
                zpsi = wrap_pi(yaw_b + rnd.gauss(0.0, vis_yaw))
                if not trk.ready or trk.age(t) > 12.0:
                    trk.init(t, zx, zy, zpsi, 0.0, sig_pos=0.15, sig_psi=0.14, sig_omega=0.14)
                    trk.last_fix = t
                else:
                    import numpy as np
                    info = np.diag([1 / vis_pos_m ** 2, 1 / vis_pos_m ** 2, 1 / vis_yaw ** 2])
                    trk._update(t, (zx, zy, zpsi), info, "pontoons")
            tracked = trk.ready and trk.age(t) is not None and trk.age(t) <= 12.0
            if tracked:
                bx, by, bpsi, bom = trk.state_at(t)
                g = guide.step(t, tuple(pos), q, vel_c, (bx, by, boat_z), heading_quat(bpsi),
                               omega=bom, vision=True)
            else:
                g = guide.step(t, tuple(pos), q, vel_c, boat_pos, boat_q, vision=False)
        else:
            g = guide.step(t, tuple(pos), q, vel_c, boat_pos, boat_q)
        c = __import__("rendezvous_geom").cone_state(tuple(pos), q, boat_pos, boat_q)
        rows.append((t, pos[0], pos[1], pos[2], yaw, elev, yaw_b, g["stage"], c["range"],
                     c["lateral"], g["yaw_rel"], c["tilt"], g["slide"], seen, tracked))
        if g["attach"]:
            # The LinkAttacher welds only inside its gate; a camera error can ask early.
            latched = bool(c["weld"])
            if latched:
                break
        if guide.failed:
            break
        # Force law (UdroneHelixController._control).
        ctl.yaw_hold, ctl.pitch_limit = g["yaw_hold"], g["pitch_limit"]
        p_des, v_des, a_des = g["point"], g["vel"], g["acc"]
        p_des = (p_des[0], p_des[1], p_des[2] + z_off)
        ctl._v_des_w = v_des
        err = tuple(p_des[i] - pos_c[i] for i in range(3))
        corr = tuple(KP_POS * e for e in err)
        n = norm(corr)
        if n > V_CORR_MAX:
            corr = tuple(v * V_CORR_MAX / n for v in corr)
        v_cmd = tuple(v_des[i] + corr[i] for i in range(3))
        if abs(pos_c[2] - p_des[2]) < I_DEPTH_BAND_M:
            depth_i = max(-I_DEPTH_MAX, min(I_DEPTH_MAX, depth_i + KI_DEPTH * (pos_c[2] - p_des[2]) * dt))
        if g["stage"] in ("close", "orbit"):
            depth_i = max(-DEPTH_I_PASS_N, min(DEPTH_I_PASS_N, depth_i))
        vb = (dot(v_cmd, fwd), dot(v_cmd, left), dot(v_cmd, up))
        drag_b = tuple(DRAG_LIN[i] * vb[i] + DRAG_QUAD[i] * vb[i] * abs(vb[i]) for i in range(3))
        force = [
            MASS_KG * (KV * (v_cmd[i] - vel_c[i]) + a_des[i])
            + fwd[i] * drag_b[0] + left[i] * drag_b[1] + up[i] * drag_b[2]
            for i in range(3)
        ]
        force[2] -= NET_BUOYANCY_N + depth_i
        fn = norm(force)
        thrust_n = max(-SURGE_N_PER_UNIT, min(SURGE_N_PER_UNIT, dot(force, fwd)))
        ctl._dir = hull_dir(ctl, force, fwd, fn)
        # Plant.
        want_yaw = math.atan2(ctl._dir[1], ctl._dir[0])
        want_elev = math.asin(max(-1.0, min(1.0, ctl._dir[2])))
        yaw = wrap_pi(yaw + dt * max(-ATT_RATE_MAX, min(ATT_RATE_MAX, wrap_pi(want_yaw - yaw) / ATT_TAU_S)))
        elev += dt * max(-ATT_RATE_MAX, min(ATT_RATE_MAX, (want_elev - elev) / ATT_TAU_S))
        ub = (dot(vel, fwd), dot(vel, left), dot(vel, up))
        f_b = (
            thrust_n - DRAG_LIN[0] * ub[0] - DRAG_QUAD[0] * ub[0] * abs(ub[0]),
            -DRAG_LIN[1] * ub[1] - DRAG_QUAD[1] * ub[1] * abs(ub[1]),
            -DRAG_LIN[2] * ub[2] - DRAG_QUAD[2] * ub[2] * abs(ub[2]),
        )
        for i in range(3):
            f_w = fwd[i] * f_b[0] + left[i] * f_b[1] + up[i] * f_b[2]
            if i == 2:
                f_w += NET_BUOYANCY_N
            vel[i] += dt * f_w / MASS_KG
            pos[i] += dt * vel[i]
        pos[2] = min(pos[2], -0.05)     # the surface
        t += dt
    return latched, guide, rows


def summary(rows, guide, latched):
    last = rows[-1]
    stages = []
    for r in rows:
        if not stages or stages[-1][0] != r[7]:
            stages.append((r[7], r[0]))
    return {
        "latched": latched,
        "t_end": round(last[0], 1),
        "stages": [(s, round(t, 1)) for s, t in stages],
        "goarounds": guide.goarounds,
        "failed": guide.failed,
        "turns_matched": round(guide.turns_matched(), 2),
        "range": round(last[8], 2), "lateral": round(last[9], 2),
        "yaw_rel_deg": round(math.degrees(last[10]), 1), "tilt_deg": round(math.degrees(last[11]), 1),
        "z": round(last[3], 2),
        "view_frac_matched": round(view_frac(rows), 3),
    }


def view_frac(rows, stages=("match", "close", "orbit")):
    sel = [r for r in rows if r[7] in stages]
    return sum(1 for r in sel if r[13]) / len(sel) if sel else 0.0


if __name__ == "__main__":
    import json
    import sys
    rate = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
    ok, gd, rr = simulate(math.radians(rate))
    print(json.dumps(summary(rr, gd, ok)))
