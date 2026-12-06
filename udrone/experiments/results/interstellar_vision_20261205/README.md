# interstellar_vision_20261205

Gazebo flights of the `interstellar_docking` mission (as in
`../interstellar_docking_20261205`) with the spin dock guided by xudrone's up
camera and planned by a QP: otter_k spins in place at 10 deg/s, xudrone
undocks, swims 7 m ahead and down to 1.8 m, matches the spin on a 1.2 m circle
under the boat, and docks while the depth below the nest closes from 1.0 m.

What the guide reads (`behaviours/run_spin_dock.py`, `UDRONE_SPINDOCK_VISION=1`,
`UDRONE_SPINDOCK_QP=1`):

- **The boat's pose and yaw rate come from the up camera** (`behaviours/spin_vision.py`):
  the olive pontoon outline back-projected onto the pontoon plane and fitted
  as two segments, plus PnP on the decoded AprilTags (10 under the deck, 11/12
  on the stern), in a Kalman filter on (x, y, heading, yaw rate) with a
  constant-rate model. The matched stages do not run without a camera track.
- **The hull's horizontal pose and attitude are PX4's estimate.** The boat
  estimate is made in that frame, so the estimator's offset cancels.
- **Gazebo stands in for three sensors:** the hull's depth (for a pressure
  sensor), the boat's waterline height (read once), and the boat's telemetry
  (its pose). The telemetry is used only to get under the boat and to pick
  which way round the symmetric outline is when a track starts; it is never
  fused once the camera has a track.
- **Gazebo is otherwise read only to grade:** the camera's error against the
  true boat, and the true weld gate at every ATTACH (`attach_truths` in the
  verdict; a latch only counts with `truth_weld=True`).
- **The matched stages fly a receding-horizon QP** (`behaviours/spin_dock_qp.py`,
  OSQP, 16 steps of 0.25 s) in the boat's frame: reference tracking, command
  limits, a soft ceiling under the boat, and soft linear constraints that keep
  the boat inside the up camera's view (linear because the nose is locked to
  the boat's heading). It plans from its own nominal trajectory (tube MPC) so
  the controller's position loop and depth trim take out buoyancy and drag.

| Episode | Spin | Result | Camera error in the matched stages, median (p90) | Notes |
|---|---|---|---|---|
| 0 | ccw | latched, after 1 go-around and 5 ATTACH | 13.5 cm (36 cm), 57 deg (90 deg) | first code: pontoon fits from under 0.55 m drifted in heading; QP hard ceiling infeasible on 200 of 2082 ticks |
| 1 | ccw | **not latched** (4 go-arounds) | 28 cm (53 cm), 5 deg (179 deg) | tag 10 read a half turn off (a wrong PnP minimum), which flipped the track; the QP planned from the measured hull, so steady pulls carried it 1-2 m off the circle |
| 2 | cw | **not flown** | - | `ic_timeout`: xudrone was left unlatched by episode 1 |
| 3 | ccw | **not flown** | - | `ic_timeout`, same cause; stopped by hand |
| 4 | ccw | latched, first ATTACH, no go-around | 3.5 cm (10.5 cm), 2.0 deg (6.7 deg), 0.65 deg/s | the committed code; no tag was decoded: the pontoon outline alone; true weld gate 0.53 m / 7.6 deg |
| 5 | cw | latched, first ATTACH, no go-around | 6.4 cm (24 cm), 1.4 deg (3.4 deg), 0.37 deg/s | true weld gate 0.48 m / 15.6 deg; the match took ~66 sim-s to settle (the hull wandered 0.5-1.5 m off the port-side circle first) |
| 6 | ccw | latched, first ATTACH, no go-around | 5.2 cm (9.2 cm), 1.5 deg (2.8 deg), 0.34 deg/s | first flight with the HUD below; true weld gate 0.42 m / 11 deg; tube 0 of 749 ticks outside |
| 7 | cw | latched, first ATTACH, no go-around | 4.1 cm (9.1 cm), 1.7 deg (5.7 deg), 0.49 deg/s | true weld gate 0.48 m / -9 deg; the HUD's outlined labels were doubled (OpenCV 5's text, fixed for 8) |
| 8 | cw | latched, after 1 go-around, first ATTACH | 21 cm (82 cm), 2.6 deg (6.4 deg), 0.51 deg/s | a long, poor match (159 sim-s): the track coasted for seconds at a time and was re-anchored 4 times, each fix moving the reference; true weld gate 0.39 m / -12 deg |
| 9 | ccw | latched, first ATTACH, no go-around, **true weld gate missed** | 6.7 cm (9.9 cm), 2.8 deg (6.9 deg), 0.56 deg/s | the camera's gate passed at 0.52 m, Gazebo's read 0.61 m / 10 deg (gate 0.55 m): ATTACH ~6 cm early; tube 0 of 719 ticks outside |

Between episodes 1 and 4: tag poses take the best-reprojecting of all PnP
candidates, preferring a level boat (tag 10 now reads correctly on 99 % of
its frames in episodes 0-1, median 0.8-1.8 deg); no pontoon fit closer than
0.75 m above the camera; a 15 deg heading gate on pontoon fits; three
agreeing tags the track rejected re-anchor it; the QP ceiling is soft, its view
term fades out over the end of the close, and it plans from its nominal (reset
to the hull past 0.4 m off: 11 and 47 resets in episodes 4 and 5). OSQP took
at most 17-21 ms per tick and never failed in episodes 4-5. Two latches on the
camera are a demonstration, not a success rate.

Episodes 6-9 fly the same guide with the spin-dock HUD
(`behaviours/spin_dock_hud.py`, drawn through `hud_overlay`'s `draw` hook) and
the SDP tube scored live. OSQP never failed (at most 14-19 ms). Five of six
camera-guided latches since episode 4 passed Gazebo's weld gate; episode 9 did
not.

## HUD

`papers/coral-preprint/interstellar_vision_hud_cw.gif` (episode 8, the final
match and close) and `..._hud_ccw.gif` (episode 9) are the recorded
`/xudrone/hud/image` frames. `..._hud_ccw_ep6.gif` is episode 6 on the first HUD
build (amber/red strip without the on-bound colour, doubled outlined labels),
with tag 10 decoded and reprojected through the close to the latch. On the up
camera:

- **view box**: the QP's soft camera-view constraint, as the dashed box the
  boat's centre must stay in (cyan while the constraint is on, red with slack);
- **features**: the boat's centre now (filled), where the planned reference
  would see it (hollow), the image error between them, and the boat's centre
  along the QP plan (orange, "+4s");
- **outline**: the tracked pontoons, their 2-sigma ellipse and heading wedge,
  Gazebo's pontoons as a grey ghost, the last fit's plane points (red if gated),
  and "outline X m away: fits off" inside 0.75 m;
- **tag PnP**: the reprojected tag model over the detection.

The strip along the top is the QP horizon (16 steps, 4 s): how much of the view
box each planned step uses, cyan where the plan rides the bound (the
constraint is active, which it is through most of the match), red past it,
grey once the view term has faded out in the close; blue ticks mark ceiling
slack. The panel lists the camera track (age, last fit outcome, sigma, error
against Gazebo marked as grading), the tags and PnP error, the QP (status, ms,
iterations, objective, active limits, view-box steps on/past, slack, nominal
resets), the SDP tube and the weld gate.

## SDP tube

`experiments/spin_dock_tube_sdp.py` fits an invariant ellipsoid to the
controller's error model, \(\dot x = A x + B w\) with
\(A = [[0, I], [-K_V K_P I, -K_V I]]\) (K_P 0.7, K_V 1.5): it minimises the
position block's trace subject to
\([[A Q + Q A^T + \alpha Q, B], [B^T, -(\alpha / w_{max}^2) I]] \preceq 0\)
(cvxpy, CLARABEL, a line search over alpha). w_max is the 95th percentile of
the unmodelled acceleration in episodes 4-5: 0.67 m/s^2 horizontal, 0.44 m/s^2
vertical. The tube is 0.77 m (horizontal) and 0.51 m (vertical), alpha 0.55,
and `P = Q^-1` is in `spin_dock_qp.py` (`TUBE_P_XY`, `TUBE_P_Z`). The HUD shows
the error's x'Px (1 = the wall) and the map draws the ring around the plan.

It is conservative and conditional: wider than the 0.55 m weld gate, and
only valid while the velocity correction is unsaturated (|e| up to 0.57 m)
and the reference moves smoothly. The verdict's `tube` block counts ticks
outside from the first entry into the tube in each match (episode 9 on; the
verdicts of 6-8 count from the run-in, so 8's 598 of 3446 includes the
approach and the go-around). Re-scored from the guide logs at 2 Hz, episodes 6,
7 and 9 never left it once inside; episode 8 left it on 12 of 82 samples
(peak x'Px 11), each time when a camera fix arrived after seconds of coasting
and moved the reference: the tube's smooth-reference assumption failing, not
the controller.

Files: `states.csv` (10 Hz Gazebo poses of both vehicles), `events.jsonl`,
`summary.json`, `spin_dock_verdict.json` (with `vision` and `qp` blocks),
`runs/`, `tags_up.jsonl` (every up-camera AprilTag detection message),
`episode_0[5-9]/spin_dock.log` (the full guide log) and
`episode_04/spin_dock_events.log` (its event lines only: the full log was
overwritten by the next flight). The raw up-camera frames (`up_raw/`, 2.7-4.5 MB
an episode) and the viewport/HUD frames are not kept here.

```bash
python3 udrone/experiments/interstellar_gif.py \
  --episode .../episode_05 --out papers/coral-preprint/interstellar_vision_cw.gif
python3 udrone/experiments/interstellar_gif.py \
  --episode .../episode_04 --out papers/coral-preprint/interstellar_vision_ccw.gif
# the SDP tube, from the trajectories of episodes 4-5:
python3 udrone/experiments/spin_dock_tube_sdp.py --episodes .../episode_04 .../episode_05
# camera estimate against Gazebo, offline, from an episode with up_raw/:
python3 udrone/experiments/spin_vision_offline.py --episode .../episode_00
```

OSQP was installed into the running `digital-twin-aquatic` container by pip;
it is not in the image, so a recreated container flies the plain reference
(the guide falls back when `osqp` does not import).
