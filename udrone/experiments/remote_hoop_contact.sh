#!/usr/bin/env bash
# Read-only contact replay over the old-code and new-code hoop episodes.
docker cp /tmp/remote_hoop_contact.py digital-twin-aquatic:/tmp/remote_hoop_contact.py
docker exec digital-twin-aquatic nice -n 15 python3 /tmp/remote_hoop_contact.py \
  v2_new_code=/root/log/coral_hoop_cem_v2_20261129 \
  v1_gen0_old_code=/root/log/coral_hoop_cem_20261128 \
  v1_gen1_old_code=/root/log/coral_hoop_cem_g01_20261128 \
  v1_paired_old_code=/root/log/coral_hoop_paired_g01_20261129
