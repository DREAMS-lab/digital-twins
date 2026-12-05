"""Dock under a boat that is spinning in place. ROS-free.

The "Interstellar docking": otter_k turns on the spot, xudrone matches the
turn and comes up into the nest from below while both rotate.

xudrone thrusts only along its hull. It cannot sit on the spin axis and turn
there, because a hull with no forward speed has no depth or sideways control
(and it rises on its 0.3 N of buoyancy). It can fly a circle, so the matched
spin is a circle flown once per boat turn with the nose locked to the boat's
heading:

  match   The circle is centred on the nest axis. The hull is then at rest in
          the boat's frame, off the quarter and below, turning with the boat.
          yaw rate > 0 (ccw from above) puts it to starboard, cw to port.
  close   The same circle, same speed, same nose lock, but its centre slides
          one radius away from the axis while the hull rises. The slide is
          timed against the boat's turn so that it ends with the hull under
          the nest. In the boat's frame the hull swings out from the quarter
          and comes up the keel line from astern.
  orbit   The circle now passes under the nest once per boat turn. ATTACH goes
          out when the hull is inside the weld gate. A pass that does not
          latch is flown again a turn later, shifted by what it missed by.

Nothing pushes the hull sideways, so the force that bends its path into a
circle is sway drag: it flies the circle with its nose turned inward (about
20 deg at 10 deg/s, set by the yaw rate far more than by the radius). The
hull's place on the circle is put that angle behind the beam so that the nose
still lies along the boat, which is what the latch needs.

The boat pose and yaw rate are whatever the caller passes: Gazebo's, or the
up camera's track (spin_vision) with vision_required, which then also keeps
the hull out of the matched stages while the camera has no track. With qp set
(spin_dock_qp), the matched stages fly a receding-horizon plan onto the
reference instead of the reference itself.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from rendezvous_geom import ATTACH_DIST_M, boat_yaw, cone_state, nest_body_offset


def wrap_pi(a: float) -> float:
    return (float(a) + math.pi) % (2.0 * math.pi) - math.pi


def clamp(v: float, lim: float) -> float:
    return max(-lim, min(lim, v))


def slew(prev, target, dt, rate):
    """Move an angle toward target by at most rate * dt."""
    if prev is None:
        return wrap_pi(target)
    err = wrap_pi(target - prev)
    step = min(abs(err), max(0.0, rate) * min(0.25, max(1e-3, dt)))
    return wrap_pi(prev + math.copysign(step, err))


def smoothstep(x: float):
    """(value, slope) of 3x^2 - 2x^3 on [0, 1]."""
    x = max(0.0, min(1.0, float(x)))
    return x * x * (3.0 - 2.0 * x), 6.0 * x * (1.0 - x)


@dataclass
class SpinDockParams:
    radius_m: float = 1.2          # circle the hull flies; speed = yaw rate x radius
    below_entry_m: float = 1.0     # depth below the nest while matching the spin
    below_end_m: float = 0.30      # depth below the nest on the pass
    slide_turns: float = 0.6       # boat turns over which the circle slides under the nest
    direction: str = "ccw"         # side to wait on before the spin is measured
    omega_min: float = 0.05        # rad/s; slower than this is not a spin
    wait_spin_s: float = 90.0      # give up if the boat never spins
    match_s: float = 6.0           # hold the matched spin this long before closing
    match_pos_m: float = 0.35
    match_yaw: float = math.radians(15.0)
    join_m: float = 0.9            # approach hands over to match inside this
    max_passes: int = 5
    max_goarounds: int = 3
    budget_s: float = 300.0
    attach_lateral_m: float = 0.25  # ATTACH this close to the axis, or at the closest point
    weld_hold_s: float = 0.25
    miss_gain: float = 0.6          # share of a pass's miss taken out of the next one


# Hull model the crab angle is computed from (the controller's drag model:
# udrone_sinusoidal_controller.py MASS_KG, DRAG_LIN, DRAG_QUAD).
MASS_KG = 13.666
DRAG_LIN = (1.2, 4.0, 4.0)
DRAG_QUAD = (3.0, 35.0, 35.0)
CRAB_MAX = math.radians(40.0)

# Steering onto the moving reference.
LOOKAHEAD_M = 0.8
DAMP_S = 0.8
LOITER_RATE = math.radians(10.0)   # circle flown while the boat is not turning
OFF_MAX = math.radians(25.0)
OFF_MAX_NEAR = math.radians(14.0)   # inside NEAR_M of the nest: stay in the yaw gate
NEAR_M = 0.9
STEER_SPEED = 0.05                  # m/s of hull speed for full steering
YAW_SLEW = 0.6                      # rad/s on top of the boat's turn
AFT_SLEW = 0.04                     # rad/s
PITCH_APPROACH = math.radians(40.0)
PITCH_MATCH = math.radians(30.0)
PITCH_CLOSE = math.radians(20.0)
Z_TRIM_GAIN = 0.08          # 1/s: true depth error -> shift of the commanded depth
Z_TRIM_MAX_M = 0.35         # (0.35 1/s and 0.6 m cycled the depth +-0.5 m every ~24 s in
Z_TRIM_BAND_M = 0.4         # Gazebo: the hull climbs or dives at only ~0.1 m/s here)
FAR_MPS = 0.15              # reference speed toward a far station (plus the position correction)
CARROT_M = 1.0
LOST_M = 1.8                        # this far off the reference: go around
BIAS_MAX_M = 0.6
QP_CEIL_ABOVE_M = 0.25      # the plan may rise this far above the reference depth...
QP_CEIL_MIN_M = 0.15        # ...but never closer than this below the nest
QP_VIEW_Z_M = 0.14          # height above the nest kept in the up camera's view (pontoon axes)
# Slide over which the view term fades out: the end of the close comes up the
# keel line under the boat, where the camera sees it anyway.
QP_VIEW_FADE = (0.5, 0.8)
# The QP plans from where its own last plan put the hull now (tube MPC), not
# from the measured hull: the controller's position loop and the depth trim
# then see, and take out, the steady pulls (buoyancy, drag) the plan's model
# lacks. Planned from the measured hull, each plan point sits a lead step
# from the hull, and those pulls carried it 1-2 m off the circle in Gazebo.
QP_NOMINAL_RESET_M = 0.4    # hull this far off its nominal: plan from the hull again


class YawRate:
    """Yaw rate of a pose stream over at least span_s, lightly smoothed."""

    def __init__(self, span_s: float = 0.5, alpha: float = 0.5):
        self.span_s = float(span_s)
        self.alpha = float(alpha)
        self._buf = []          # (t, unwrapped yaw)
        self._yaw0 = 0.0
        self.rate = 0.0
        self.turned = 0.0       # unwrapped yaw since the first sample

    def update(self, t: float, yaw: float) -> float:
        t, yaw = float(t), float(yaw)
        if self._buf and t < self._buf[-1][0]:
            self._buf = []
        if not self._buf:
            self._buf.append((t, yaw))
            self._yaw0 = yaw - self.turned
            return self.rate
        last_t, last_y = self._buf[-1]
        if t <= last_t + 1e-6:
            return self.rate
        un = last_y + wrap_pi(yaw - last_y)
        self._buf.append((t, un))
        self.turned = un - self._yaw0
        while len(self._buf) > 2 and t - self._buf[1][0] >= self.span_s:
            self._buf.pop(0)
        t0, y0 = self._buf[0]
        if t - t0 >= 0.6 * self.span_s:
            raw = (un - y0) / (t - t0)
            self.rate += self.alpha * (raw - self.rate)
        return self.rate


def side_sign(omega: float, omega_min: float, hint: str = "ccw") -> float:
    """+1 for a ccw spin, -1 for cw; the hint decides while the boat is still."""
    if abs(omega) >= omega_min:
        return 1.0 if omega > 0.0 else -1.0
    return -1.0 if str(hint).lower() == "cw" else 1.0


def crab_angle(turn_rate: float, speed: float) -> float:
    """Inward nose angle of a hull whose path turns at turn_rate at `speed`.

    The centripetal force m * turn_rate * speed comes from sway drag on the
    sideways slip (speed * sin) and from the inward part of the thrust, which
    in steady flight equals the surge drag.
    """
    need = MASS_KG * abs(float(turn_rate))
    v = max(0.0, float(speed))
    a = DRAG_LIN[1] + DRAG_LIN[0] + DRAG_QUAD[0] * v
    b = DRAG_QUAD[1] * v
    s = need / a if b < 1e-9 else (-a + math.sqrt(a * a + 4.0 * b * need)) / (2.0 * b)
    return math.asin(min(math.sin(CRAB_MAX), s))


def circle_phi(sign: float, aft: float = 0.0) -> float:
    """Boat-frame bearing of the hull from its circle's centre: abeam, on the
    side that points a co-rotating hull along the boat, and `aft` behind that."""
    return -float(sign) * (0.5 * math.pi + float(aft))


def steer_heading(yaw_ref, pos, vel, point, point_vel, off_max, hull_speed):
    """Heading that brings a nose-thrust hull onto a moving point's track.

    The offset from the reference heading grows with the sideways miss and is
    damped by the sideways closing speed. A hull that is backing up steers the
    other way, and one that is not moving cannot steer, so the offset scales
    with the speed along the nose.
    """
    lx, ly = -math.sin(yaw_ref), math.cos(yaw_ref)
    e_left = (float(point[0]) - float(pos[0])) * lx + (float(point[1]) - float(pos[1])) * ly
    de_left = (float(point_vel[0]) - float(vel[0])) * lx + (float(point_vel[1]) - float(vel[1])) * ly
    off = clamp(math.atan2(e_left + DAMP_S * de_left, LOOKAHEAD_M), off_max)
    return wrap_pi(float(yaw_ref) + off * clamp(float(hull_speed) / STEER_SPEED, 1.0)), e_left


def reference(boat_pos, boat_vel, yaw_b, omega, sign, aft, aft_dot, radius,
              slide, slide_dot, theta_end, below, below_dot, bias=(0.0, 0.0)):
    """Point, velocity and acceleration of the hull's place on its circle.

    The circle's centre is the nest axis moved by -slide * radius along the
    fixed world bearing theta_end, plus `bias`. The hull is at boat-frame
    bearing circle_phi(sign, aft) from that centre, so it goes round once per
    boat turn.
    """
    theta = float(yaw_b) + circle_phi(sign, aft)
    w = float(omega) - float(sign) * float(aft_dot)
    rx, ry = math.cos(theta), math.sin(theta)
    tx, ty = -ry, rx
    ex, ey = math.cos(theta_end), math.sin(theta_end)
    point = (
        float(boat_pos[0]) + radius * rx - slide * radius * ex + bias[0],
        float(boat_pos[1]) + radius * ry - slide * radius * ey + bias[1],
        float(boat_pos[2]) - float(below),
    )
    vel = (
        float(boat_vel[0]) + w * radius * tx - slide_dot * radius * ex,
        float(boat_vel[1]) + w * radius * ty - slide_dot * radius * ey,
        -float(below_dot),
    )
    acc = (-w * w * radius * rx, -w * w * radius * ry, 0.0)
    return point, vel, acc


def path_heading(vel, acc):
    """(nose heading, crab angle) for flying this velocity with this turn.

    vel is the horizontal velocity through the water. The heading is its
    direction turned toward the inside of the path by the crab angle for that
    turn rate. (None, 0) when the reference is nearly still.
    """
    vx, vy = float(vel[0]), float(vel[1])
    v = math.hypot(vx, vy)
    if v < 0.03:
        return None, 0.0
    cross = vx * float(acc[1]) - vy * float(acc[0])
    crab = crab_angle(abs(cross) / (v * v), v)
    return wrap_pi(math.atan2(vy, vx) + math.copysign(crab, cross)), crab


@dataclass
class SpinDockGuide:
    """Stage machine and reference for one spin dock. Call step() every tick."""

    p: SpinDockParams = field(default_factory=SpinDockParams)
    stage: str = "approach"
    goarounds: int = 0
    passes: int = 0
    failed: str = ""
    qp: object = None              # spin_dock_qp.SpinDockQP, or None for the plain reference
    vision_required: bool = False   # boat pose is the camera's: no matched stage without it

    def __post_init__(self):
        self.yaw_rate = YawRate()
        self.omega = 0.0
        self._sign = side_sign(0.0, self.p.omega_min, self.p.direction)
        self._last_tm = None
        self._arrive_tm = None      # at the station with the boat not spinning
        self._loiter_yaw = None     # stand-in boat heading while it is not spinning
        self._still_tm = 0.0        # last time the boat was seen spinning
        self._match_tm = None       # start of the current matched spell
        self._aft = 0.0             # hull's place on the circle, behind the beam
        self._yaw_out = None
        self._weld_tm = None
        self._range_prev = None
        self._slide_turn0 = None    # boat's unwrapped yaw when the slide began
        self._theta_end = 0.0       # world bearing of the hull on its circle at the pass
        self._bias = (0.0, 0.0)
        self._z_trim = 0.0          # m, commanded depth above the reference (learned)
        self._lap = None            # closest point of the current lap
        self._seen_wait_tm = None
        self._nominal = None        # (tm, plan positions, plan velocities) of the last QP plan
        self.nominal_resets = 0
        self._pass_turn = None      # boat's unwrapped yaw at the next pass under the nest
        self.matched_turn0 = None   # boat's unwrapped yaw when the spin was matched
        self.stats = {"matched_s": None, "close_s": None, "attach_s": None, "pass_miss_m": []}
        self.out = None

    # ---- helpers ---------------------------------------------------------
    def _go_around(self, events, why):
        self.goarounds += 1
        events.append(f"SPINDOCK_GOAROUND #{self.goarounds} {why}")
        if self.goarounds > self.p.max_goarounds and not self.failed:
            self.failed = f"lost the matched spin {self.goarounds} times ({why})"
        self.stage = "approach"
        self._match_tm = self._weld_tm = self._slide_turn0 = None
        self._lap = self._pass_turn = None
        self._bias = (0.0, 0.0)
        self._yaw_out = None
        self._nominal = None

    def _plan_start(self, tm, auv_pos, auv_vel):
        """Where the last plan has the hull now, or the hull itself if it is too far off that."""
        nom = self._nominal
        if nom is not None:
            t0, ps, vs = nom
            f = (tm - t0) / self.qp.dt
            if 0.0 <= f < len(ps) - 1:
                i = int(f)
                a = f - i
                p = tuple(ps[i][j] + a * (ps[i + 1][j] - ps[i][j]) for j in range(3))
                v = tuple(vs[i][j] + a * (vs[i + 1][j] - vs[i][j]) for j in range(3))
                if math.dist(p, auv_pos) <= QP_NOMINAL_RESET_M:
                    return p, v
        if nom is not None:
            self.nominal_resets += 1
        return tuple(auv_pos), tuple(auv_vel)

    def turns_matched(self) -> float:
        """Turns the boat has made since the hull matched its spin."""
        if self.matched_turn0 is None:
            return 0.0
        return abs(self.yaw_rate.turned - self.matched_turn0) / (2.0 * math.pi)

    def _slide(self, sign):
        """(slide, d slide / dt) from the boat's turn since the slide began."""
        if self._slide_turn0 is None:
            return 0.0, 0.0
        span = 2.0 * math.pi * self.p.slide_turns
        s, ds = smoothstep(sign * (self.yaw_rate.turned - self._slide_turn0) / span)
        return s, ds * abs(self.omega) / span

    # ---- one tick --------------------------------------------------------
    def _slide_at(self, sign, dturn):
        """Slide value the boat's turn will have given after turning another dturn rad."""
        if self._slide_turn0 is None:
            return 0.0
        span = 2.0 * math.pi * self.p.slide_turns
        return smoothstep(sign * (self.yaw_rate.turned + dturn - self._slide_turn0) / span)[0]

    def _plan(self, tm, auv_pos, auv_vel, boat_pos, boat_vel, yaw_st, omega_ff, sign, aft_dot, sliding):
        """Run the QP over the reference carried forward at the boat's yaw rate."""
        p, qp = self.p, self.qp
        refs, heads, ceils = [], [], []
        nest_z = float(boat_pos[2])
        for k in range(qp.n + 1):
            tau = k * qp.dt
            dturn = omega_ff * tau
            s = self._slide_at(sign, dturn) if sliding else 0.0
            s2 = self._slide_at(sign, dturn + omega_ff * 0.05) if sliding else 0.0
            s_dot = (s2 - s) / 0.05
            below = p.below_entry_m + (p.below_end_m - p.below_entry_m) * s
            below_dot = (p.below_end_m - p.below_entry_m) * s_dot
            pt, vl, _acc = reference(
                boat_pos, boat_vel, yaw_st + dturn, omega_ff, sign, self._aft, aft_dot, p.radius_m,
                s, s_dot, self._theta_end, below, below_dot, self._bias,
            )
            refs.append(((pt[0], pt[1], pt[2] + self._z_trim), vl))
            heads.append(yaw_st + dturn)
            ceils.append(nest_z - max(QP_CEIL_MIN_M, below - QP_CEIL_ABOVE_M) + self._z_trim)
        s_now = self._slide_at(sign, 0.0) if sliding else 0.0
        a, b = QP_VIEW_FADE
        view_w = 1.0 - max(0.0, min(1.0, (s_now - a) / (b - a)))
        p0, v0 = self._plan_start(tm, auv_pos, auv_vel)
        plan = qp.solve(p0, v0, refs, (float(boat_pos[0]), float(boat_pos[1])),
                        nest_z + QP_VIEW_Z_M, heads, ceils, view_weight=view_w)
        self._nominal = None if plan is None else (tm, plan["plan"], plan["vplan"])
        if plan is not None:
            plan["nominal"] = (p0, v0)
            plan["ref"] = [r[0] for r in refs]
        return plan

    def step(self, tm, auv_pos, auv_q, auv_vel, boat_pos, boat_q, boat_vel=(0.0, 0.0, 0.0),
             omega=None, vision=True):
        """Reference for this tick.

        omega: the boat's yaw rate if the caller measures it (the camera's
        tracker); otherwise it is differenced from boat_q. vision: whether
        boat_pos/boat_q are a live camera track (see vision_required).

        Returns a dict: point, vel, acc (world), yaw_hold (None = nose free),
        pitch_limit, stage, attach (send ATTACH now), events (lines to print),
        cone (rendezvous_geom.cone_state), and what the reference is made of.
        """
        p = self.p
        events = []
        dt = 0.05 if self._last_tm is None else min(0.25, max(1e-3, tm - self._last_tm))
        self._last_tm = tm
        yaw_b = boat_yaw(boat_q)
        self.omega = self.yaw_rate.update(tm, yaw_b)
        if omega is not None:
            self.omega = float(omega)
        seen = bool(vision) or not self.vision_required
        spinning = abs(self.omega) >= p.omega_min
        if spinning:
            self._sign = side_sign(self.omega, p.omega_min, p.direction)
            self._still_tm = tm
        sign = self._sign
        omega_ff = self.omega if spinning else 0.0
        # The hull cannot hover (it rises when it stops), so beside a boat
        # that is not turning it flies the same circle on its own: the
        # station goes round as if the boat were turning at LOITER_RATE.
        yaw_st = yaw_b
        if spinning or self.stage != "approach":
            self._loiter_yaw = None
        elif self._loiter_yaw is not None:
            self._loiter_yaw = wrap_pi(self._loiter_yaw + sign * LOITER_RATE * dt)
            yaw_st, omega_ff = self._loiter_yaw, sign * LOITER_RATE
        cone = cone_state(auv_pos, auv_q, boat_pos, boat_q)
        below_hull = -nest_body_offset(auv_pos, boat_pos, boat_q)[2]
        hull_yaw = math.atan2(
            2.0 * (auv_q[0] * auv_q[3] + auv_q[1] * auv_q[2]),
            1.0 - 2.0 * (auv_q[2] ** 2 + auv_q[3] ** 2),
        )
        hull_speed = float(auv_vel[0]) * math.cos(hull_yaw) + float(auv_vel[1]) * math.sin(hull_yaw)

        if tm >= p.budget_s and not self.failed:
            self.failed = (
                "matched the spin but did not latch" if self.matched_turn0 is not None
                else "did not match the spin of otter_k"
            )

        # Reference: the hull's place on its circle.
        slide, slide_dot = self._slide(sign) if self.stage in ("close", "orbit") else (0.0, 0.0)
        crab = crab_angle(omega_ff, abs(omega_ff) * p.radius_m)
        aft_new = self._aft + clamp(crab - self._aft, AFT_SLEW * dt)
        aft_dot = (aft_new - self._aft) / dt
        self._aft = aft_new
        below = p.below_entry_m + (p.below_end_m - p.below_entry_m) * slide
        below_dot = (p.below_end_m - p.below_entry_m) * slide_dot
        point, vel, acc = reference(
            boat_pos, boat_vel, yaw_st, omega_ff, sign, self._aft, aft_dot, p.radius_m,
            slide, slide_dot, self._theta_end, below, below_dot, self._bias,
        )
        err = tuple(point[i] - float(auv_pos[i]) for i in range(3))
        e_h = math.hypot(err[0], err[1])
        e3 = math.sqrt(e_h * e_h + err[2] * err[2])
        yaw_ref, crab_now = path_heading((vel[0] - boat_vel[0], vel[1] - boat_vel[1]), acc)
        if yaw_ref is None:
            yaw_ref = yaw_b

        yaw_hold = None
        pitch_limit = PITCH_APPROACH
        attach = False

        if self.stage == "approach":
            if e3 <= p.join_m and not seen and spinning and self._seen_wait_tm is None:
                self._seen_wait_tm = tm
                events.append("SPINDOCK_WAIT_CAMERA at the station; no camera track of otter_k yet")
            if e3 <= p.join_m and seen:
                if spinning:
                    self.stage = "match"
                    self._match_tm = None
                    self._arrive_tm = None
                    self._yaw_out = hull_yaw
                    events.append(
                        f"SPINDOCK_MATCH circle r={p.radius_m:.2f} below={below:.2f} "
                        f"side={'starboard' if sign > 0 else 'port'} "
                        f"omega={math.degrees(self.omega):+.1f} deg/s crab={math.degrees(crab):.0f} deg")
                elif self._loiter_yaw is None:
                    self._loiter_yaw = yaw_b
                    if self._arrive_tm is None:
                        self._arrive_tm = tm
                        events.append(
                            f"SPINDOCK_WAIT otter_k is not spinning; circling {below:.2f} m "
                            f"under it at r={p.radius_m:.2f}")
            if self._loiter_yaw is not None:
                pitch_limit = PITCH_MATCH
            if not spinning and tm - self._still_tm >= p.wait_spin_s and not self.failed:
                self.failed = f"otter_k did not spin in {p.wait_spin_s:.0f} s"
            if self.stage == "approach" and e3 > CARROT_M:
                # Keep the reference local; the far station is a direction, not a jump.
                # Its velocity is the hull's way there, not the station's way
                # round the boat: the controller takes "forward" from it.
                k = CARROT_M / e3
                point = tuple(float(auv_pos[i]) + err[i] * k for i in range(3))
                vel = tuple(float(boat_vel[i]) + FAR_MPS * err[i] / e3 for i in range(3))
                acc = (0.0, 0.0, 0.0)

        if self.stage in ("match", "close", "orbit"):
            off_max = OFF_MAX_NEAR if cone["range"] <= NEAR_M else OFF_MAX
            target, _e_left = steer_heading(
                yaw_ref, auv_pos, auv_vel, point, vel, off_max, hull_speed)
            # The boat's own turn carries the slewed heading with it.
            carried = None if self._yaw_out is None else self._yaw_out + omega_ff * dt
            self._yaw_out = slew(carried, target, dt, YAW_SLEW)
            yaw_hold = self._yaw_out
            pitch_limit = PITCH_MATCH if self.stage == "match" else PITCH_CLOSE
            if not seen:
                self._go_around(events, "lost otter_k in the up camera")
            elif not spinning and tm - self._still_tm > 6.0:
                self._go_around(events, "otter_k stopped spinning")
            elif e_h > LOST_M:
                self._go_around(events, f"lost the reference ({e_h:.1f} m)")

        if self.stage == "match":
            ok = e3 <= p.match_pos_m and abs(wrap_pi(hull_yaw - yaw_b)) <= p.match_yaw
            if not ok:
                self._match_tm = None
            elif self._match_tm is None:
                self._match_tm = tm
            elif tm - self._match_tm >= p.match_s:
                span = 2.0 * math.pi * p.slide_turns
                self.stage = "close"
                self._slide_turn0 = self.yaw_rate.turned
                # Where on its circle the hull will be when the slide ends.
                self._theta_end = yaw_b + circle_phi(sign, self._aft) + sign * span
                self._pass_turn = self._slide_turn0 + sign * span
                self._lap = None
                if self.matched_turn0 is None:
                    self.matched_turn0 = self.yaw_rate.turned
                    self.stats["matched_s"] = tm
                self.stats["close_s"] = tm
                events.append(
                    f"SPINDOCK_MATCHED err={e3:.2f} m yaw={math.degrees(wrap_pi(hull_yaw - yaw_b)):+.0f} deg "
                    f"omega={math.degrees(self.omega):+.1f} deg/s -> closing over "
                    f"{p.slide_turns:g} turn")
        elif self.stage in ("close", "orbit"):
            if self.stage == "close" and slide >= 1.0:
                self.stage = "orbit"
            # Closest point of this lap, and the verdict a quarter turn past the nest.
            if self._lap is None or cone["range"] < self._lap["range"]:
                nest = cone["nest"]
                self._lap = {
                    "range": cone["range"], "lateral": cone["lateral"], "below": below_hull,
                    "miss": (float(auv_pos[0]) - nest[0], float(auv_pos[1]) - nest[1]),
                    "yaw": cone["yaw"],
                }
            if sign * (self.yaw_rate.turned - self._pass_turn) >= 0.5 * math.pi:
                lap = self._lap
                self.passes += 1
                self.stats["pass_miss_m"].append(round(lap["range"], 3))
                bx = self._bias[0] - p.miss_gain * lap["miss"][0]
                by = self._bias[1] - p.miss_gain * lap["miss"][1]
                bn = math.hypot(bx, by)
                if bn > BIAS_MAX_M:
                    bx, by = bx * BIAS_MAX_M / bn, by * BIAS_MAX_M / bn
                self._bias = (bx, by)
                events.append(
                    f"SPINDOCK_PASS #{self.passes} missed: closest {lap['range']:.2f} m "
                    f"(lateral {lap['lateral']:.2f}, below {lap['below']:.2f}, "
                    f"yaw {math.degrees(lap['yaw']):+.0f} deg) -> shift "
                    f"({self._bias[0]:+.2f},{self._bias[1]:+.2f})")
                self._lap = None
                self._pass_turn += sign * 2.0 * math.pi
                if self.passes >= p.max_passes and not self.failed:
                    self.failed = f"passed under the nest {self.passes} times without latching"

        # ATTACH inside the weld gate, once the hull has matched the spin.
        if self.stage in ("close", "orbit") and cone["weld"]:
            if self._weld_tm is None:
                self._weld_tm = tm
                events.append(
                    f"SPINDOCK_WELD gate range={cone['range']:.2f} lateral={cone['lateral']:.2f} "
                    f"yaw={math.degrees(cone['yaw']):+.0f} deg tilt={math.degrees(cone['tilt']):.0f} deg")
            closing = self._range_prev is not None and cone["range"] < self._range_prev - 1e-4
            if tm - self._weld_tm >= p.weld_hold_s and (
                cone["lateral"] <= p.attach_lateral_m or not closing
            ):
                attach = True
                if self.stats["attach_s"] is None:
                    self.stats["attach_s"] = tm
        else:
            self._weld_tm = None
        self._range_prev = cone["range"]

        # The estimator's vertical velocity can be wrong by tenths of a m/s,
        # which holds the hull off the commanded depth by about as many
        # tenths of a metre. The depth below the nest is measured, so the
        # error is integrated and the commanded depth moved against it.
        if self.stage in ("match", "close", "orbit"):
            dz = below_hull - below                 # > 0: the hull is too deep
            if abs(dz) < Z_TRIM_BAND_M:
                self._z_trim = clamp(self._z_trim + Z_TRIM_GAIN * dz * dt, Z_TRIM_MAX_M)
            point = (point[0], point[1], point[2] + self._z_trim)

        plan = None
        if self.qp is not None and self.stage in ("match", "close", "orbit"):
            plan = self._plan(tm, auv_pos, auv_vel, boat_pos, boat_vel, yaw_st, omega_ff, sign, aft_dot,
                              self.stage in ("close", "orbit"))
            if plan is not None:
                point, vel, acc = plan["point"], plan["vel"], plan["acc"]

        self.out = {
            "point": point, "vel": vel, "acc": acc,
            "yaw_hold": yaw_hold, "pitch_limit": pitch_limit,
            "stage": self.stage, "attach": attach, "events": events, "cone": cone,
            "below": below, "below_hull": below_hull, "slide": slide,
            "omega": self.omega, "sign": sign, "aft": self._aft, "crab": crab_now,
            "err": e3, "err_h": e_h, "yaw_rel": wrap_pi(hull_yaw - yaw_b),
            "bias": self._bias, "theta_end": self._theta_end, "z_trim": self._z_trim,
            "qp": plan,
            "qp_plan": None if plan is None else plan["plan"],
            "vision": bool(vision),
        }
        return self.out


def preview(boat_pos, guide: SpinDockGuide, n: int = 48):
    """HUD polyline: the circle the hull is flying now, at the reference depth."""
    p = guide.p
    out = guide.out or {}
    slide = float(out.get("slide", 0.0))
    below = float(out.get("below", p.below_entry_m))
    cx = float(boat_pos[0]) - slide * p.radius_m * math.cos(guide._theta_end) + guide._bias[0]
    cy = float(boat_pos[1]) - slide * p.radius_m * math.sin(guide._theta_end) + guide._bias[1]
    z = float(boat_pos[2]) - below
    return [
        (cx + p.radius_m * math.cos(2.0 * math.pi * k / n),
         cy + p.radius_m * math.sin(2.0 * math.pi * k / n), z)
        for k in range(n + 1)
    ]


__all__ = [
    "ATTACH_DIST_M", "SpinDockGuide", "SpinDockParams", "YawRate", "circle_phi", "crab_angle",
    "path_heading", "preview", "reference", "side_sign", "slew", "smoothstep", "steer_heading",
    "wrap_pi",
]
