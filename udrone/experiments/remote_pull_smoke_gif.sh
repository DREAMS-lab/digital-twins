#!/usr/bin/env bash
set -euo pipefail
CTR=digital-twin-aquatic
SRC=/root/log/coral_full_loop_smoke_20261128c
HOST=/tmp/coral_full_loop_smoke_20261128c
rm -rf "$HOST"
mkdir -p "$HOST"
docker cp "$CTR:$SRC/." "$HOST/"
ls -la "$HOST" "$HOST/episode_00" || true
# GIF on host if matplotlib+pillow available
python3 /home/jdas/digital-twins/udrone/experiments/campaign_overlay_gif.py \
  --root "$HOST" \
  --out /home/jdas/digital-twins/papers/coral-preprint/full_loop_smoke_overlay.gif \
  --title "full-loop short smoke" \
  --frames 60 --fps 10 --stride 5 || echo gif_failed
ls -la /home/jdas/digital-twins/papers/coral-preprint/full_loop_smoke_overlay.gif || true
