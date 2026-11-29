#!/usr/bin/env bash
# Usage: remote_bg.sh <script> <logfile> <pidfile>
set -euo pipefail
script=$1
logfile=$2
pidfile=$3
sed -i 's/\r$//' "$script"
nohup bash "$script" >"$logfile" 2>&1 &
echo $! >"$pidfile"
echo "started pid=$(cat "$pidfile") log=$logfile"
sleep 2
head -30 "$logfile" || true
