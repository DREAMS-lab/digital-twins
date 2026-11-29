#!/usr/bin/env bash
# Hoop CEM v2 generation 0 (before the punch fix): tables + contact replay.
CTR=digital-twin-aquatic
for f in remote_hoop_gen_report.py remote_hoop_contact.py remote_hoop_punch.py; do
  sed -i 's/\r$//' /tmp/$f; docker cp /tmp/$f $CTR:/tmp/$f
done
echo "===== v2 gen 0 (new hoop code, before punch fix) ====="
docker exec $CTR python3 /tmp/remote_hoop_gen_report.py /root/log/coral_hoop_cem_v2_20261129 0
echo "===== v1 gen 0 (old hoop code), same candidates and starts ====="
docker exec $CTR python3 /tmp/remote_hoop_gen_report.py /root/log/coral_hoop_cem_20261128 0
echo "===== contact replay ====="
docker exec $CTR nice -n 15 python3 /tmp/remote_hoop_contact.py \
  v2_new_code=/root/log/coral_hoop_cem_v2_20261129 \
  v1_gen0_old_code=/root/log/coral_hoop_cem_20261128
docker exec $CTR cp /tmp/hoop_contact.json /root/log/coral_hoop_cem_v2_20261129/contact_replay.json
docker exec $CTR ls /root/log/coral_hoop_cem_v2_20261129
