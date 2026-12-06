#!/bin/bash
# Stop the moonfall twin's PX4 instances and Gazebo (leaves the uXRCE agent running).
pkill -f '[b]in/px4' || true
pkill -f '[g]z sim' || true
sleep 2
pkill -9 -f '[b]in/px4' || true
pkill -9 -f '[g]z sim' || true
rm -f /tmp/px4_lock-* /tmp/px4-sock-* 2>/dev/null || true
echo stopped
