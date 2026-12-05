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

Between episodes 1 and 4: tag poses take the best-reprojecting of all PnP
candidates, preferring a level boat (tag 10 now reads correctly on 99 % of
its frames in episodes 0-1, median 0.8-1.8 deg); no pontoon fit closer than
0.75 m above the camera; a 15 deg heading gate on pontoon fits; three
agreeing tags the track rejected re-anchor it; the QP ceiling is soft, its view
term fades out over the end of the close, and it plans from its nominal (reset
to the hull past 0.4 m off: 11 and 47 resets in episodes 4 and 5). OSQP took
at most 17-21 ms per tick and never failed in episodes 4-5. Two latches on the
camera are a demonstration, not a success rate.

Files: `states.csv` (10 Hz Gazebo poses of both vehicles), `events.jsonl`,
`summary.json`, `spin_dock_verdict.json` (with `vision` and `qp` blocks),
`runs/`, `tags_up.jsonl` (every up-camera AprilTag detection message),
`episode_05/spin_dock.log` (the full guide log) and
`episode_04/spin_dock_events.log` (its event lines only: the full log was
overwritten by the next flight). The raw up-camera frames (`up_raw/`, 2.7-4.5 MB
an episode) and the viewport/HUD frames are not kept here.

```bash
python3 udrone/experiments/interstellar_gif.py \
  --episode .../episode_05 --out papers/coral-preprint/interstellar_vision_cw.gif
python3 udrone/experiments/interstellar_gif.py \
  --episode .../episode_04 --out papers/coral-preprint/interstellar_vision_ccw.gif
# camera estimate against Gazebo, offline, from an episode with up_raw/:
python3 udrone/experiments/spin_vision_offline.py --episode .../episode_00
```

OSQP was installed into the running `digital-twin-aquatic` container by pip;
it is not in the image, so a recreated container flies the plain reference
(the guide falls back when `osqp` does not import).
