# interstellar_docking_20261205

Gazebo flights of the `interstellar_docking` mission in the Kiwanis twin
(`udrone/registry/missions/interstellar_docking.yaml`): otter_k spins in place
at 10 deg/s, xudrone undocks, swims 7 m ahead and down to 1.8 m, matches the
spin on a 1.2 m circle under the boat, and docks while the depth below the nest
closes from 1.0 m to 0.30 m. Guidance uses the simulator's poses of both
vehicles, not the cameras.

| Episode | Spin | Result | Notes |
|---|---|---|---|
| 0 | ccw | latched, first ATTACH | first code; true depth below the nest at the pass 0.49 m |
| 1 | ccw | latched, first ATTACH | far approach fixed; true depth at the pass 0.00 m |
| 2 | ccw | latched, first ATTACH | guide on the Gazebo hull pose, depth trim gain 0.35 1/s; 0.28-0.32 m |
| 3 | cw | **aborted, not latched** | the 0.35 1/s depth trim cycled the depth by about 0.5 m; never matched. No `summary.json` (the driver was interrupted) |
| 4 | ccw | latched, first ATTACH | depth trim 0.08 1/s (the committed code); up camera 2.0 rad from here on |
| 5 | cw | latched, first ATTACH | |
| 6 | ccw | latched, first ATTACH | |
| 7 | cw | latched, first ATTACH | source of `papers/coral-preprint/interstellar_docking_cw.gif` |

Episodes 4-7, from the Gazebo poses in `states.csv`: 0.89-1.16 m below the nest
in the 8 s before the close, 0.24-0.39 m in the last 2 s, `spin_dock` 43-58
sim-s, boat drift 2-33 mm. Seven latches are a demonstration, not a success
rate.

Files: `states.csv` (10 Hz Gazebo poses of both vehicles), `events.jsonl`,
`summary.json`, `spin_dock_verdict.json`, `spin_dock.log`, `runs/`, and for
episodes 5-7 `tags_up.jsonl` (every up-camera AprilTag detection message).
`campaign.json` was written at episode 0 and still carries the first wording of
the mission sentence ("fall back 7 m"; the swim goes 7 m ahead). `index.jsonl`
has no line for episode 3. Viewport, HUD and raw up-camera frames are not kept
here.

Estimator note: the AUV controller flies PX4's estimate, which was off against
Gazebo by up to 0.39 m/s in vertical velocity and 0.47 m in position in these
flights (`est_off_max_m` in the verdicts). `spin_dock` guides on the Gazebo hull
pose and trims the depth on the measured depth below the nest; the other AUV
skills fly the raw estimate.

```bash
python3 udrone/experiments/interstellar_gif.py \
  --episode udrone/experiments/results/interstellar_docking_20261205/episode_07 \
  --out papers/coral-preprint/interstellar_docking_cw.gif
```
(The up-camera pane needs `up_raw/` frames beside `states.csv`; without them the
GIF has the top-down and depth panes only.)
