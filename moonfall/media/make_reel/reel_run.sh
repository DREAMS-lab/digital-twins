#!/bin/bash
export GZ_PARTITION=moonfall ROS_DOMAIN_ID=63
source /opt/ros/humble/setup.bash
CFG=/root/.gz/sim/8/gui.config
[ -f $CFG.orig ] || cp $CFG $CFG.orig
cp /tmp/reel_gui.config $CFG
rm -rf /tmp/reel_frames /root/moonfall/runs/reel.jsonl /tmp/reel_stop
python3 /tmp/reel_rec.py /root/moonfall/runs/reel.jsonl /tmp/reel_frames > /tmp/reel_rec.log 2>&1 &
REC=$!
SPIN=10 VISION=1 SEED=1 TAG=reel DOCK_ARGS=--dither /root/moonfall/dock.sh > /root/log/manual_reel.out 2>&1
wait $REC
cp $CFG.orig $CFG
grep RESULT /root/log/manual_reel.out | tail -1
ls /tmp/reel_frames | wc -l
