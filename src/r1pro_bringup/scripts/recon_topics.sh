#!/bin/bash
# Operator-runnable Phase 0 runtime recon.
# REQUIRES Galaxea R1PROBody.d already running.
# Captures topic rates + LiDAR frame_id + BMS sample etc. to docs/recon_topics.log.
set -u

DOCS_DIR="${1:-$HOME/r1pro_nav_ws/docs}"
mkdir -p "$DOCS_DIR"
OUT="$DOCS_DIR/recon_topics.log"

{
  echo "=== Runtime topic recon ==="
  date
  echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-}"
  echo
  echo "--- Topic list ---"
  ros2 topic list 2>/dev/null | sort
  echo
  echo "--- Rates (5s windows) ---"
  for t in /hdas/lidar_chassis_left /hdas/imu_chassis /hdas/feedback_chassis /hdas/bms /controller; do
    echo "  $t :"
    timeout 5 ros2 topic hz "$t" 2>&1 | tail -3 | sed 's/^/    /'
  done
  echo
  echo "--- LiDAR frame_id ---"
  timeout 3 ros2 topic echo /hdas/lidar_chassis_left --field header.frame_id --once 2>&1 | head -3
  echo
  echo "--- IMU frame_id + covariance (first 30 lines) ---"
  timeout 3 ros2 topic echo /hdas/imu_chassis --once 2>&1 | head -30
  echo
  echo "--- Chassis feedback sample ---"
  timeout 3 ros2 topic echo /hdas/feedback_chassis --once 2>&1
  echo
  echo "--- cmd_vel pipeline info ---"
  ros2 topic info /motion_target/target_speed_chassis 2>&1
  echo
  echo "--- BMS sample ---"
  timeout 3 ros2 topic echo /hdas/bms --once 2>&1
  echo
} | tee "$OUT"

# TF tree
( ros2 run tf2_tools view_frames 2>&1 && mv frames.pdf "$DOCS_DIR/recon_tf.pdf" && echo "TF graph -> $DOCS_DIR/recon_tf.pdf" ) || echo "view_frames failed (this is ok if run before description launch)"

echo
echo "Recon captured to $OUT"
