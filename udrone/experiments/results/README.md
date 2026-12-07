# CoRAL experiment results

Campaign logs and media for Kiwanis twin trials. **Every sim / CEM / RL
campaign must also leave a sped-up GIF under `papers/coral-preprint/`**
(next to `baseline_tours.gif` / `baseline_tours_overlay.gif`). Numeric logs
stay here.

| Directory | What |
|---|---|
| `baseline_20261128/` | Ten nest tours (detach → approach tag → hoop → rendezvous). `states.csv` at 10 Hz, per-trial `summary.json` / `events.jsonl`, `index.jsonl`. |
| `boat_circle_20261128/` | Boat circle lap acceptance (20 m @ 0.5 m/s). |
| `rl_kinematic_20261128/` | In-container kinematic PPO kickoff reports. |
| `interstellar_docking_20261205/` | `interstellar_docking`: xudrone docks under otter_k while it spins at 10 deg/s. Seven latched episodes (ccw and cw), one aborted; see its README. GIF `papers/coral-preprint/interstellar_docking_cw.gif`. |
| `interstellar_vision_20261205/` | The same mission with the spin dock guided by xudrone's up camera (pontoon outline and tags) and planned by a QP. Six flights of the final code latched on the first ATTACH, five inside the true weld gate; see its README. Figure `papers/coral-preprint/spin_dock.pdf` from `udrone/experiments/spin_dock_figure.py`. |
| *(next)* `cem_*` | Live Gazebo CEM: per-candidate `states.csv` + generation JSON; GIF required. |

Rebuild the baseline GIF from this tree:

```bash
python3 udrone/experiments/baseline_tours_gif.py \
  --root udrone/experiments/results/baseline_20261128 \
  --out papers/coral-preprint/baseline_tours.gif
```
