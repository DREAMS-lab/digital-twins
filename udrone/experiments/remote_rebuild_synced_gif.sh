#!/usr/bin/env bash
set -euo pipefail
python3 <<'PY'
from PIL import Image
import glob
root = "/tmp/coral_views_smoke_20261128/episode_00/views/gz"
paths = sorted(glob.glob(root + "/f*.png"))
for p in paths:
    im = Image.open(p)
    w, h = im.size
    keep = max(int(w * 0.68), min(w, int(h * 1.35)))
    if keep < w:
        im.crop((0, 0, keep, h)).save(p)
print("cropped", len(paths))
PY
python3 /home/jdas/digital-twins/udrone/experiments/campaign_synced_gif.py \
  --episode /tmp/coral_views_smoke_20261128/episode_00 \
  --out /home/jdas/digital-twins/papers/coral-preprint/full_loop_synced.gif \
  --title "full-loop short smoke synced" \
  --frames 48 --fps 10 --stride 2 --pane 320
# also refresh recorder in container
docker cp /home/jdas/digital-twins/udrone/experiments/episode_view_recorder.py \
  digital-twin-aquatic:/root/udrone_boat/experiments/episode_view_recorder.py
