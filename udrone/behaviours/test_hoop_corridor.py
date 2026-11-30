"""Hoop approach corridor + glide path (rendezvous analogue)."""
import math

from hoop_geom import (
    APPROACH_ARRIVE_M,
    APPROACH_STANDOFF_M,
    GATE_ARRIVE_M,
    GATE_STANDOFF_M,
    HOOP_AXIS,
    HOOP_CENTER,
    approach_point,
    approach_station,
    authored_ring_lock,
    leg_clock,
    blind_hold,
    exit_station,
    gate_station,
    hoop_corridor,
    hoop_glide_path,
    hoop_pass,
    HULL_CLEAR_M,
    RING_TOUCH_M,
    axes_from_rpy,
    plane_sample,
    punch_abort,
    punch_aligned,
    punch_centered,
    punch_steer,
    ready_to_punch,
    ring_clearance,
    surge_speed,
    through_dir,
)


def main():
    c = HOOP_CENTER
    # Vehicle west of the ring: approach from the west, through +east.
    west = (0.5, 0.2, -4.6)
    th = through_dir(west, c, HOOP_AXIS)
    assert th[0] > 0.9, th
    ap = approach_station(c, HOOP_AXIS, west)
    assert ap[0] < c[0], ap
    assert abs(ap[0] - (c[0] - APPROACH_STANDOFF_M)) < 1e-6
    gt = gate_station(c, th)
    assert abs(gt[0] - (c[0] - GATE_STANDOFF_M)) < 1e-6
    ex = exit_station(c, th)
    assert ex[0] > c[0]
    # Frozen open-loop exit = centre + EXIT_STANDOFF_M * through (unit xy).
    from hoop_geom import EXIT_STANDOFF_M
    frozen = (
        c[0] + EXIT_STANDOFF_M * th[0],
        c[1] + EXIT_STANDOFF_M * th[1],
        ex[2],
    )
    assert math.dist(ex, frozen) < 1e-6, (ex, frozen)

    # Last-metre early-punch geometry: ~1.2 m short of gate, on-axis → still
    # commit in hoop_corridor; run_hoop latches through only when lat/depth ready.
    early = (gt[0] - 1.2 * th[0], gt[1] - 1.2 * th[1], gt[2])
    early_c = hoop_corridor(early, c, HOOP_AXIS, prev_phase="commit")
    assert early_c["phase"] == "commit", early_c
    assert early_c["dist_gate"] <= 1.25, early_c
    assert abs(early_c["lat"]) <= 0.28, early_c
    # Deep / off-axis at the same range must stay outside the punch lat gate.
    deep_off = (early[0], early[1] + 0.55, early[2] - 0.80)
    deep_c = hoop_corridor(deep_off, c, HOOP_AXIS, prev_phase="commit")
    assert deep_c["phase"] == "commit", deep_c
    assert abs(deep_c["lat"]) > 0.28, deep_c

    far = hoop_corridor(west, c, HOOP_AXIS)
    assert far["phase"] == "approach", far
    assert far["dist_approach"] > APPROACH_ARRIVE_M

    at_ap = hoop_corridor(ap, c, HOOP_AXIS, prev_phase="approach")
    assert at_ap["phase"] == "commit", at_ap
    assert at_ap["in_funnel"]

    # Mid-funnel sticky commit.
    mid = ((ap[0] + gt[0]) / 2.0, 0.0, ap[2])
    mid_c = hoop_corridor(mid, c, HOOP_AXIS, prev_phase="commit")
    assert mid_c["phase"] == "commit", mid_c

    at_gate = hoop_corridor(gt, c, HOOP_AXIS, prev_phase="commit")
    assert at_gate["phase"] == "through", at_gate
    assert at_gate["dist_gate"] <= GATE_ARRIVE_M + 1e-9

    # Off-axis at the gate: stay on commit (do not punch toward the rim).
    off = (gt[0], 0.55, gt[2])
    off_c = hoop_corridor(off, c, HOOP_AXIS, prev_phase="commit")
    assert off_c["phase"] == "commit", off_c
    assert off_c["lat"] > 0.4

    gp = hoop_glide_path(c, HOOP_AXIS, vehicle=west)
    assert len(gp["paths"]) >= 5
    assert len(gp["markers"]) >= 4
    assert gp["approach"][0] < gp["gate"][0] < gp["opening"][0] < gp["exit"][0]

    # Vehicle east of the ring: approach from the east, through −east.
    east = (10.0, 0.0, -4.6)
    th_e = through_dir(east, c, HOOP_AXIS)
    assert th_e[0] < -0.9, th_e
    ap_e = approach_station(c, HOOP_AXIS, east)
    assert ap_e[0] > c[0]

    # Punch gates are per axis. 0.20 m left used to pass a combined-lat check.
    assert punch_centered(0.10, -0.10)
    assert not punch_centered(0.20, 0.0)
    assert not punch_centered(0.0, 0.20)
    on_plane = plane_sample((6.0, 0.05, -4.60), c, HOOP_AXIS)
    assert on_plane["radial"] < 0.40
    assert hoop_pass(on_plane, 0.90)
    assert not hoop_pass(on_plane, 0.40)
    assert not hoop_pass(None, 1.2)
    graze = dict(on_plane)
    graze["radial"] = 0.55
    assert not hoop_pass(graze, 1.2)

    from hoop_geom import corridor_lead_point
    # Beside the opening, a clamped projection is not "at the gate".
    beside = hoop_corridor((c[0], 4.0, c[2]), c, HOOP_AXIS, through=th)
    assert not beside["on_segment"], beside
    assert not beside["near_tube"], beside
    assert beside["through"][0] > 0.9
    assert beside["approach"][0] < c[0]
    # On the segment: capture, and the lead stays short of the gate.
    mid_pt = ((ap[0] + gt[0]) / 2.0, 0.0, ap[2])
    on_c = hoop_corridor(mid_pt, c, HOOP_AXIS, through=th)
    assert on_c["on_segment"] and on_c["near_tube"], on_c
    lead_pt, _s_cmd, lead = corridor_lead_point(
        on_c["approach"], on_c["gate"], on_c["s_prog"], on_c["length_m"],
    )
    assert 0.0 < lead < 0.15
    assert math.dist(lead_pt, on_c["gate"]) > 0.8
    # Before the station: not on the tube, so the runner goes to the station.
    before = hoop_corridor(west, c, HOOP_AXIS, through=th)
    assert not before["on_segment"] and not before["near_tube"]
    # A graze past the plane must not flip a frozen through-direction.
    past = hoop_corridor((c[0] + 1.5, 0.0, c[2]), c, HOOP_AXIS, through=th)
    assert past["through"][0] > 0.9, past["through"]
    assert past["approach"][0] < c[0]
    assert not past["on_segment"]
    # A centre on the authored ring locks even when it sits low in the image.
    assert authored_ring_lock((6.05, 0.1, -4.70))
    assert not authored_ring_lock((5.03, 1.65, -2.98))  # shallow rim blob
    assert not authored_ring_lock((6.1, 0.0, -5.90))    # bed
    # Moving east through the plane: the sample one second back stays west.
    graze_pos = (c[0] + 0.05, 0.10, c[2] - 0.37)
    backed = approach_point(graze_pos, (0.30, 0.0, 0.0))
    assert backed[0] < c[0]
    assert through_dir(backed, c, HOOP_AXIS)[0] > 0.9
    # Still: no invented velocity, so the geometric side stands.
    assert approach_point(graze_pos, (0.0, 0.0, 0.0))[0] == graze_pos[0]
    # Surge is full until the last metre, then zero past the exit.
    assert surge_speed(2.0) == 0.60
    assert surge_speed(0.5) == 0.30
    assert surge_speed(-0.4) == 0.0
    # Centered 1.1 m short of the gate is still the hold, not the surge.
    assert not ready_to_punch(1.1, 0.0, 0.0)
    assert ready_to_punch(0.40, 0.10, -0.10)
    assert not ready_to_punch(0.40, 0.20, 0.0)
    # The surge waits for a nose on the commanded heading and a dead slide.
    # The 2026-11-29 touches entered at 0.13-0.33 m/s sideways, 17-55 deg
    # off, or backing out nose-away after an abort.
    assert punch_aligned(0.05, math.radians(8.0), 0.5)
    assert not punch_aligned(0.21, math.radians(8.0), 0.5)
    assert not punch_aligned(0.05, math.radians(33.0), 0.5)
    assert not punch_aligned(0.05, math.radians(-167.0), 60.0)
    # A slide that outlasts the wait is left to the steering; a nose that is
    # still off the heading is not.
    assert punch_aligned(0.21, math.radians(8.0), 3.0)
    assert not punch_aligned(0.21, math.radians(33.0), 3.0)
    # The hull hovers nose-down; a surge from that attitude dives.
    assert punch_aligned(0.05, math.radians(8.0), 0.5, pitch=math.radians(9.0))
    assert not punch_aligned(0.05, math.radians(8.0), 60.0, pitch=math.radians(33.0))
    # Punch steering: nose toward the axis, bounded, straight once the nose is in.
    assert punch_steer(-1.0, 0.0, 0.0) == 0.0
    assert -math.radians(20.0) <= punch_steer(-1.0, 0.15, 0.0) < -math.radians(10.0)
    assert punch_steer(-1.0, -0.15, 0.0) == -punch_steer(-1.0, 0.15, 0.0)
    assert punch_steer(-1.0, 0.0, 0.10) < 0.0 < punch_steer(-1.0, 0.0, -0.10)
    assert punch_steer(-1.0, 2.0, 0.0) == -math.radians(20.0)
    assert punch_steer(-0.15, 0.15, 0.0) == 0.0
    # Abort before the nose arrives uses the hull's clearance, not its centre.
    # A metre out the steering still has room; at the tube it does not.
    assert not punch_abort(-1.0, 0.15, 0.15)
    assert not punch_abort(-1.2, 0.40, 0.0)
    assert punch_abort(-1.2, 0.55, 0.0)
    assert punch_abort(-0.30, 0.0, -0.30)
    assert not punch_abort(-0.30, 0.0, -0.25)
    assert punch_abort(-0.21, 0.27, 0.0)
    # Nose at the tube, centre still in front: 0.32 m off is a scrape
    # (hull clears only inside 0.28 m). 0.20 m off is still a pass.
    assert punch_abort(-0.10, 0.32, 0.0)
    assert not punch_abort(-0.10, 0.20, 0.0)
    # 2026-11-29 smoke: 0.15 m low and sinking 0.23 m/s at 0.58 m/s, 0.5 m
    # short of the tube. The offset alone aborted 0.26 m out, too late to stop.
    assert not punch_abort(-0.70, -0.04, -0.15)
    assert punch_abort(-0.70, -0.04, -0.15, vel=(0.58, 0.03, -0.23))
    assert not punch_abort(-0.70, -0.04, -0.15, vel=(0.58, 0.03, 0.05))
    # Further out the steering still has the run to use.
    assert not punch_abort(-1.10, 0.15, 0.0, vel=(0.30, 0.20, 0.0))
    assert punch_abort(0.10, 0.50, 0.0)
    assert not punch_abort(0.30, 0.50, 0.0)
    # Hull box against the ring tube. Level and on the axis, the nearest
    # corner is about 0.30 m from the tube.
    level = axes_from_rpy(0.0, 0.0, 0.0)
    on_axis = ring_clearance(c, *level)
    assert 0.28 < on_axis["clear"] < 0.34, on_axis
    # HULL_CLEAR_M off the axis still clears at any roll, by about 2 cm.
    for roll_deg in (0.0, 20.0, 45.0):
        for ang_deg in (0.0, 45.0, 90.0, 200.0):
            ang = math.radians(ang_deg)
            p = (c[0], c[1] + HULL_CLEAR_M * math.sin(ang), c[2] + HULL_CLEAR_M * math.cos(ang))
            gap = ring_clearance(p, *axes_from_rpy(math.radians(roll_deg), 0.0, 0.0))
            assert gap["clear"] > RING_TOUCH_M, (roll_deg, ang_deg, gap)
    # 0.40 m off the axis is inside the old pass disk and on the tube.
    scrape = ring_clearance((c[0], c[1] + 0.40, c[2]), *level)
    assert scrape["clear"] < 0.0, scrape
    # The nose reaches the tube while the centre is still 0.2 m short of the plane.
    nose = ring_clearance((c[0] - 0.20, c[1] + 0.39, c[2]), *level)
    assert nose["clear"] <= RING_TOUCH_M and nose["body"][0] > 0.1, nose
    # Heading west through the ring, same result: the box is symmetric.
    west_axes = axes_from_rpy(0.0, 0.0, math.pi)
    nose_w = ring_clearance((c[0] + 0.20, c[1] - 0.39, c[2]), *west_axes)
    assert nose_w["clear"] <= RING_TOUCH_M and nose_w["body"][0] > 0.1, nose_w
    # A metre short of the ring nothing is close.
    assert ring_clearance((c[0] - 1.0, c[1], c[2]), *level)["clear"] > 0.7
    # Search clock: dive, start once, and pause through a shallow bob.
    z_ring = -4.626
    hold, held, t0, shallow_t = leg_clock(0.0, z_ring, 0.40, False, None, 10.0, None)
    assert hold and not held and t0 is None
    hold, held, t0, shallow_t = leg_clock(z_ring, z_ring, 0.40, False, None, 12.0, None)
    assert not hold and held and t0 == 12.0 and shallow_t is None
    hold, held, t0, shallow_t = leg_clock(z_ring + 0.50, z_ring, 0.40, True, 12.0, 15.0, None)
    assert hold and held and t0 == 12.0 and shallow_t == 15.0
    hold, held, t0, shallow_t = leg_clock(z_ring + 0.50, z_ring, 0.40, True, 12.0, 16.0, 15.0)
    assert hold and shallow_t == 15.0
    hold, held, t0, shallow_t = leg_clock(z_ring, z_ring, 0.40, True, 12.0, 18.0, 15.0)
    assert not hold and held and abs(t0 - 15.0) < 1e-9 and shallow_t is None
    # Below the ring, hold the clock and climb before the leg walks.
    hold, held, t0, shallow_t = leg_clock(z_ring - 3.0, z_ring, 0.40, False, None, 20.0, None)
    assert hold and not held
    # A lost ring keeps the last plan for a few seconds, then search resumes.
    # It does not invent a sighting.
    assert blind_hold(True, 2.0, True) == "fly"
    assert blind_hold(True, 6.0, True) == "fly"
    assert blind_hold(True, 6.1, True) == "search"
    assert blind_hold(True, 2.0, False) == "search"
    assert blind_hold(False, 0.0, True) == "search"
    print("hoop corridor ok")


if __name__ == "__main__":
    main()
