"""Offline checks for spin_dock_geom (guidance) and spin_dock_sim (reduced
closed loop). ROS-free. In the container it also checks that the reduced
model's hull law is the controller's.

The closed-loop cases run the reduced model, not Gazebo: they show the
guidance is self-consistent, not that the hull flies it.
"""
from __future__ import annotations

import math
import os
import sys

sys.path.insert(0, os.environ.get("UDRONE_SRC", "/root/udrone_boat/src"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import spin_dock_geom as g  # noqa: E402
import spin_dock_sim as sim  # noqa: E402
from rendezvous_geom import cone_state, nest_body_offset  # noqa: E402

RATE = math.radians(10.0)

# ---- crab angle: the hull's own drag must supply the turn.
for rate_dps, speed in ((6.0, 0.13), (10.0, 0.21), (15.0, 0.31)):
    w = math.radians(rate_dps)
    crab = g.crab_angle(w, speed)
    s = math.sin(crab)
    side = (g.DRAG_LIN[1] + g.DRAG_QUAD[1] * speed * s) * speed * s
    surge = (g.DRAG_LIN[0] + g.DRAG_QUAD[0] * speed) * speed
    assert abs(side + surge * s - g.MASS_KG * w * speed) < 1e-6, (rate_dps, crab)
    assert math.radians(8.0) < crab < math.radians(30.0), (rate_dps, math.degrees(crab))
assert g.crab_angle(0.0, 0.2) == 0.0
assert abs(g.crab_angle(5.0, 0.2) - g.CRAB_MAX) < 1e-9  # clamped, never NaN
assert g.crab_angle(RATE, 0.21) == g.crab_angle(-RATE, 0.21)

# ---- side and heading: ccw waits to starboard, cw to port, nose along the boat.
assert g.side_sign(0.0, 0.05, "ccw") == 1.0 and g.side_sign(0.0, 0.05, "cw") == -1.0
assert g.side_sign(-0.2, 0.05, "ccw") == -1.0 and g.side_sign(0.2, 0.05, "cw") == 1.0
for sign in (1.0, -1.0):
    for yaw_b in (0.0, 1.0, -2.5):
        w = sign * RATE
        point, vel, acc = g.reference((3.0, -2.0, 0.1), (0.0, 0.0, 0.0), yaw_b, w, sign,
                                      0.0, 0.0, 1.2, 0.0, 0.0, 0.0, 1.0, 0.0)
        # Boat-frame left component of the hull's offset: negative is starboard.
        left = -(point[0] - 3.0) * math.sin(yaw_b) + (point[1] + 2.0) * math.cos(yaw_b)
        assert abs(left + sign * 1.2) < 1e-9, (sign, yaw_b, left)
        assert abs(point[2] - (0.1 - 1.0)) < 1e-12
        assert abs(g.wrap_pi(math.atan2(vel[1], vel[0]) - yaw_b)) < 1e-9     # moving along the boat
        assert abs(math.hypot(vel[0], vel[1]) - RATE * 1.2) < 1e-9
        head, crab = g.path_heading(vel, acc)
        # The nose is turned toward the nest axis by the crab angle.
        assert abs(g.wrap_pi(head - yaw_b) - sign * crab) < 1e-9 and crab > 0.1
assert g.path_heading((0.0, 0.01, 0.0), (0.0, 0.0, 0.0)) == (None, 0.0)


# ---- the reference velocity is the derivative of the reference point.
def ref_at(t, sign=1.0):
    w = sign * RATE
    boat = (0.05 * t, -0.02 * t, 0.0)
    slide, ds = g.smoothstep(t / 20.0)
    aft, aft_dot = 0.2 + 0.01 * t, 0.01
    return g.reference(boat, (0.05, -0.02, 0.0), 0.3 + w * t, w, sign, aft, aft_dot, 1.2,
                       slide, ds / 20.0, 1.1, 1.0 - 0.7 * slide, -0.7 * ds / 20.0)


for sign in (1.0, -1.0):
    for t in (2.0, 9.0, 17.0):
        h = 1e-4
        a, b = ref_at(t - h, sign)[0], ref_at(t + h, sign)[0]
        vel = ref_at(t, sign)[1]
        for i in range(3):
            assert abs((b[i] - a[i]) / (2 * h) - vel[i]) < 1e-5, (sign, t, i)

# ---- the slide ends with the hull under the nest axis, whatever the yaw.
for sign in (1.0, -1.0):
    yaw0, aft = 0.7, 0.3
    span = 2.0 * math.pi * 0.6
    theta_end = yaw0 + g.circle_phi(sign, aft) + sign * span
    point, vel, _acc = g.reference((1.0, 2.0, 0.0), (0.0, 0.0, 0.0), yaw0 + sign * span,
                                   sign * RATE, sign, aft, 0.0, 1.2, 1.0, 0.0, theta_end, 0.3, 0.0)
    assert math.hypot(point[0] - 1.0, point[1] - 2.0) < 1e-9 and abs(point[2] + 0.3) < 1e-12
    # ... moving at omega x radius, the nose then `aft` short of the boat's heading.
    assert abs(math.hypot(vel[0], vel[1]) - RATE * 1.2) < 1e-9
    assert abs(g.wrap_pi(math.atan2(vel[1], vel[0]) - (yaw0 + sign * span)) + sign * aft) < 1e-9

assert g.smoothstep(-1.0) == (0.0, 0.0) and g.smoothstep(2.0) == (1.0, 0.0)
assert g.smoothstep(0.5) == (0.5, 1.5)

# ---- yaw rate through the +-pi wrap, and turn counting.
for w in (RATE, -RATE):
    est = g.YawRate()
    t = 0.0
    while t < 80.0:
        rate = est.update(t, g.wrap_pi(3.0 + w * t))
        t += 0.05
    assert abs(rate - w) < 1e-3, (w, rate)
    assert abs(est.turned - w * (t - 0.05)) < 1e-6
est = g.YawRate()
est.update(5.0, 0.2)
est.update(1.0, 0.2)                       # time went back (sim reset): start again
assert est.rate == 0.0

# ---- steering: toward the point, damped, reversed when backing, none at rest.
head, e_left = g.steer_heading(0.0, (0, 0), (0.2, 0), (0, 0.5), (0.2, 0), 0.4, 0.2)
assert e_left == 0.5 and 0.0 < head <= 0.4
head, _ = g.steer_heading(0.0, (0, 0), (0.2, 0), (0, -0.5), (0.2, 0), 0.4, 0.2)
assert -0.4 <= head < 0.0
assert abs(g.steer_heading(0.0, (0, 0), (0.2, 0), (0, 5.0), (0.2, 0), 0.4, 0.2)[0] - 0.4) < 1e-12
assert g.steer_heading(0.0, (0, 0), (-0.2, 0), (0, 0.5), (-0.2, 0), 0.4, -0.2)[0] < 0.0
assert abs(g.steer_heading(1.0, (0, 0), (0, 0), (0, 0.5), (0, 0), 0.4, 0.0)[0] - 1.0) < 1e-12
# Already closing sideways at 1 m/s on a 0.5 m miss: steer back, not further in.
assert g.steer_heading(0.0, (0, 0), (0.2, 1.0), (0, 0.5), (0.2, 0), 0.4, 0.2)[0] < 0.0

# ---- closed loop on the reduced model.
ok, guide, rows = sim.simulate(RATE)
assert ok and not guide.failed and guide.goarounds == 0 and guide.passes == 0, sim.summary(rows, guide, ok)
stages = [r[7] for r in rows]
assert stages.index("match") < stages.index("close"), "stage order"
last = rows[-1]
assert last[8] <= 0.55 and abs(last[10]) <= math.radians(28.0) and last[11] <= math.radians(28.0), last
# "Losing depth slowly": through the close the hull only rises, and gently.
close = [r for r in rows if r[7] in ("close", "orbit")]
assert close[0][3] < close[-1][3] - 0.5, (close[0][3], close[-1][3])
rise = [(b[3] - a[3]) / (b[0] - a[0]) for a, b in zip(close, close[1:])]
assert max(rise) < 0.20 and min(rise) > -0.03, (max(rise), min(rise))
# Counted from the end of the matched hold: the weld gate opens just before
# the slide (slide_turns of a boat turn) is over.
assert 0.5 <= guide.turns_matched() <= guide.p.slide_turns, guide.turns_matched()
# The hull never comes up into the pontoons: outside the weld gate it stays
# at least 0.25 m below the nest.
for r in close:
    assert r[8] <= 0.55 or (0.0 - r[3]) >= 0.25, r

# cw is the mirror image (mirror the start across the boat's keel line).
ok_cw, guide_cw, rows_cw = sim.simulate(-RATE, start=(-7.0, -0.5, -1.8),
                                        params=g.SpinDockParams(direction="cw"))
assert ok_cw and len(rows_cw) == len(rows), (len(rows_cw), len(rows))
for a_row, b_row in zip(rows, rows_cw):
    assert abs(a_row[1] - b_row[1]) < 1e-6 and abs(a_row[2] + b_row[2]) < 1e-6
    assert abs(a_row[3] - b_row[3]) < 1e-6 and a_row[7] == b_row[7]
assert guide_cw.out["sign"] == -1.0 and guide.out["sign"] == 1.0
# The direction is only a hint: the measured spin decides the side.
ok_hint, guide_hint, _rows = sim.simulate(-RATE, start=(-7.0, -0.5, -1.8))
assert ok_hint and guide_hint.out["sign"] == -1.0 and guide_hint.p.direction == "ccw"

# From any side, pointing any way, the run in stays between the depth it
# started at and the depth it matches at. (A far reference that carried the
# station's velocity pitched the nose the wrong way: the hull surfaced beside
# the boat, in Gazebo and here.)
for start, yaw0 in (((7.03, 1.32, -1.84), 2.85), ((4.0, 6.0, -1.2), 2.0),
                    ((0.5, -7.0, -1.8), -1.57), ((-5.0, -5.0, -1.8), 0.8)):
    for rate in (RATE, -RATE):
        ok_a, guide_a, rows_a = sim.simulate(rate, start=start, start_yaw=yaw0, boat_z=-0.14)
        assert ok_a and guide_a.goarounds == 0, (start, rate, sim.summary(rows_a, guide_a, ok_a))
        run_in = [r[3] for r in rows_a if r[7] == "approach"]
        assert start[2] - 0.1 <= min(run_in) and max(run_in) <= -0.14 - 1.0 + 0.15, (
            start, rate, min(run_in), max(run_in))
        for r in rows_a:
            assert r[8] <= 0.55 or r[9] >= 1.0 or (-0.14 - r[3]) >= 0.25, (start, rate, r)

# The estimator's errors (PX4 minus Gazebo; in the first Gazebo flights its
# vertical velocity was off by up to 0.39 m/s and its position by 0.19 m, and
# the hull passed anywhere from 0.0 to 0.5 m under the nest). The pass is now
# flown on the measured depth below the nest: 0.30 m, whatever the estimator says.
for z_off, vz_bias in ((0.0, -0.35), (0.0, 0.30), (0.19, -0.30), (-0.19, 0.30), (0.19, 0.30)):
    ok_e, guide_e, rows_e = sim.simulate(RATE, start=(7.03, 1.32, -1.84), start_yaw=2.85,
                                         boat_z=-0.14, z_off=z_off, vz_bias=vz_bias)
    below_end = -0.14 - rows_e[-1][3]
    assert ok_e and guide_e.passes == 0, (z_off, vz_bias, sim.summary(rows_e, guide_e, ok_e))
    assert 0.24 <= below_end <= 0.36, (z_off, vz_bias, below_end)
    for r in rows_e:
        assert r[8] <= 0.55 or r[9] >= 1.0 or (-0.14 - r[3]) >= 0.25, (z_off, vz_bias, r)
# Without the depth trim the same errors put the hull at the nest's own height.
_gain, g.Z_TRIM_GAIN = g.Z_TRIM_GAIN, 0.0
_ok, _guide, rows_e = sim.simulate(RATE, start=(7.03, 1.32, -1.84), start_yaw=2.85,
                                   boat_z=-0.14, vz_bias=-0.35)
g.Z_TRIM_GAIN = _gain
assert -0.14 - rows_e[-1][3] < 0.10, -0.14 - rows_e[-1][3]

# Other rates and starts.
for rate, start, yaw0 in ((6.0, (-7.0, 0.5, -1.8), 0.0), (15.0, (-7.0, 0.5, -1.8), 0.0),
                          (-15.0, (-7.0, 0.5, -1.8), 0.0), (10.0, (4.0, 6.0, -1.2), 2.0),
                          (8.0, (-3.0, -5.0, -2.5), -1.0)):
    ok_n, guide_n, rows_n = sim.simulate(math.radians(rate), start=start, start_yaw=yaw0)
    assert ok_n, (rate, start, sim.summary(rows_n, guide_n, ok_n))

# A boat that never spins: fail, with the reason, and never an ATTACH.
ok_still, guide_still, rows_still = sim.simulate(0.0, duration_s=120.0)
assert not ok_still and guide_still.failed == "otter_k did not spin in 90 s", guide_still.failed
assert all(r[7] == "approach" for r in rows_still)
# ... and it waited on its circle 1 m under the boat (it cannot hover), not
# drifting up into the pontoons.
wait = [r for r in rows_still if r[0] > 30.0]
assert all(1.05 < r[9] < 1.35 and -1.1 < r[3] < -0.9 for r in wait), (
    min(r[9] for r in wait), max(r[9] for r in wait), max(r[3] for r in wait))
turned = sum(abs(g.wrap_pi(b[4] - a[4])) for a, b in zip(wait, wait[1:]))
assert turned > 1.4 * math.pi, turned                    # going round, not parked
# Whenever the boat starts, from any place on that circle, it still docks.
for late in (40.0, 63.0, 75.0):
    for rate in (RATE, -RATE):
        ok_w, guide_w, rows_w = sim.simulate(rate, spin_from_s=late)
        assert ok_w and guide_w.goarounds == 0, (late, rate, sim.summary(rows_w, guide_w, ok_w))

# A boat that stops mid-close: go around, then the same reason.
ok_stop, guide_stop, rows_stop = sim.simulate(RATE, spin_until_s=40.0)
assert not ok_stop and guide_stop.goarounds >= 1 and "did not spin" in guide_stop.failed

# A pass that cannot reach the weld gate is counted, then the skill gives up.
far = g.SpinDockParams(below_end_m=0.80, max_passes=2)
ok_far, guide_far, rows_far = sim.simulate(RATE, params=far)
assert not ok_far and guide_far.passes == 2, (guide_far.passes, guide_far.failed)
assert guide_far.failed == "passed under the nest 2 times without latching", guide_far.failed
assert len(guide_far.stats["pass_miss_m"]) == 2 and min(guide_far.stats["pass_miss_m"]) > 0.55
assert guide_far.stats["attach_s"] is None

# The budget: the reason says how far it got.
slow = g.SpinDockParams(budget_s=10.0)
ok_b, guide_b, _rows = sim.simulate(RATE, params=slow, duration_s=40.0)
assert not ok_b and guide_b.failed == "did not match the spin of otter_k", guide_b.failed
slow = g.SpinDockParams(budget_s=guide.stats["matched_s"] + 3.0)
ok_b, guide_b, _rows = sim.simulate(RATE, params=slow, duration_s=60.0)
assert not ok_b and guide_b.failed == "matched the spin but did not latch", guide_b.failed

# ---- the weld gate used here is the dock's (rendezvous_geom), nest at the boat origin.
q0 = sim.quat_from(0.0, 0.0)
assert cone_state((0.0, 0.0, -0.3), q0, (0.0, 0.0, 0.0), q0)["weld"]
assert not cone_state((0.0, 0.0, -0.6), q0, (0.0, 0.0, 0.0), q0)["weld"]
assert not cone_state((0.0, 0.0, -0.3), sim.quat_from(0.6, 0.0), (0.0, 0.0, 0.0), q0)["weld"]
assert abs(nest_body_offset((0.0, 0.0, -0.3), (0.0, 0.0, 0.0), q0)[2] + 0.3) < 1e-9

# ---- in the container: the reduced model's hull law is the controller's.
try:
    import udrone_sinusoidal_controller as ctl
except Exception as ex:                     # no rclpy / px4_msgs on this machine
    print(f"spin_dock_geom: controller not importable here ({type(ex).__name__}); "
          "hull-law equality not checked")
else:
    for name in ("MASS_KG", "SURGE_N_PER_UNIT", "KP_POS", "V_CORR_MAX", "KV", "KI_DEPTH",
                 "I_DEPTH_MAX", "HEAD_MIN_N", "HEAD_TURN_N", "HEAD_BEHIND_RAD"):
        if hasattr(ctl, name):
            assert getattr(ctl, name) == getattr(sim, name), name
    assert tuple(ctl.DRAG_LIN) == tuple(g.DRAG_LIN) and tuple(ctl.DRAG_QUAD) == tuple(g.DRAG_QUAD)
    print("spin_dock_geom: reduced-model constants match the controller")

print("spin_dock_geom ok")
