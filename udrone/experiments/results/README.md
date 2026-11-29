# CoRAL experiment results

Campaign logs and media for Kiwanis twin trials. GIFs for paper figures also
live under `papers/coral-preprint/` (same repo). Dump upcoming RL / CEM trial
GIFs next to `baseline_tours.gif` there, and put the numeric logs here.

| Directory | What |
|---|---|
| `baseline_20261128/` | Ten nest tours (detach → approach tag → hoop → rendezvous). `states.csv` at 10 Hz, per-trial `summary.json` / `events.jsonl`, `index.jsonl`. |
| *(future)* `rl_*` / `cem_*` | Learning campaigns: per-episode records and promotion tests. |

Rebuild the baseline GIF from this tree:

```bash
python3 udrone/experiments/baseline_tours_gif.py \
  --root udrone/experiments/results/baseline_20261128 \
  --out papers/coral-preprint/baseline_tours.gif
```
