#!/usr/bin/env bash
# Record one odometry-comparison run (for compare_odometry.py).
#
#   src/rover_nav/scripts/record_odom_run.sh loop_01      -> ~/autonav_logs/loop_01
#
# Start the stack with the EKF first (./field_test.sh ekf:=true), then run this; Ctrl-C stops.
set -euo pipefail

if [[ $# -ne 1 || -z "$1" ]]; then
  echo "usage: $0 NAME   (records to ~/autonav_logs/NAME)" >&2
  exit 1
fi
mkdir -p "$HOME/autonav_logs"
exec ros2 bag record -o "$HOME/autonav_logs/$1" /odom /odometry/filtered /imu /scan /tf /tf_static
