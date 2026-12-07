#!/bin/bash
# Stop the lunar south pole twin: PX4, Gazebo and the ROS side (leaves the uXRCE agent running).
PATTERNS=('[b]in/px4' '[g]z sim' '[p]arameter_bridge .*lunar' '[l]unar_south_pole/ros/' '[r]qt_image_view /lunar/hud')
for p in "${PATTERNS[@]}"; do pkill -f "$p" || true; done
sleep 2
for p in "${PATTERNS[@]}"; do pkill -9 -f "$p" || true; done
rm -f /tmp/px4_lock-* /tmp/px4-sock-* 2>/dev/null || true
echo stopped
