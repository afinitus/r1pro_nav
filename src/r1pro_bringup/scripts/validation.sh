#!/bin/bash
# Phase 11 validation helper. Runs a named test and records a rosbag in docs/validation/.
#
# Usage:
#   ./validation.sh V1   # cold-start readiness check
#   ./validation.sh V5   # 1 m forward goal
# etc.
#
# See README for the full V1-V12 matrix.
set -u

TEST="${1:-help}"
DOCS_DIR="${DOCS_DIR:-$HOME/r1pro_nav_ws/docs/validation}"
mkdir -p "$DOCS_DIR"

bag() {
  local name="$1"; shift
  ros2 bag record -o "$DOCS_DIR/${name}_$(date +%Y%m%d_%H%M%S)" "$@"
}

case "$TEST" in
  V1)
    echo "V1 — cold start readiness check"
    echo "Checking rates + Nav2 lifecycle..."
    for t in /scan /odometry/filtered /map; do
      echo -n "$t: "
      timeout 3 ros2 topic hz "$t" 2>&1 | tail -2
    done
    echo
    for n in /bt_navigator /planner_server /controller_server /amcl; do
      echo -n "$n: "
      ros2 lifecycle get "$n" 2>&1 | tail -1
    done
    ;;
  V2)  echo "V2 — RC teleop 2m x 2m square. Drive robot in a square, return to start."
       echo "Recording /odometry/filtered + TF for 2 minutes..."
       timeout 120 bag V2_rc_square /odometry/filtered /tf /tf_static ;;
  V3)  echo "V3 — map a room.  tmuxp load sessions/mapping.yaml, drive, save the map." ;;
  V4)  echo "V4 — restart + re-localize. Post-restart, use 2D Pose Estimate in RViz. Rotate in place."
       echo "Recording /amcl_pose + /particle_cloud for 60s..."
       timeout 60 bag V4_relocalize /amcl_pose /particle_cloud /tf ;;
  V5)  echo "V5 — 1 m forward goal. Use RViz 2D Nav Goal, 1 m ahead. Recording path + cmd_vel..."
       timeout 40 bag V5_1m_goal /plan /cmd_vel /motion_target/target_speed_chassis /odometry/filtered ;;
  V6)  echo "V6 — around-corner goal. Use RViz 2D Nav Goal into an adjacent room."
       timeout 120 bag V6_corner /plan /cmd_vel /motion_target/target_speed_chassis /odometry/filtered ;;
  V7)  echo "V7 — stationary human in path. Stand in front of robot during navigation."
       timeout 60 bag V7_stationary_human /plan /cmd_vel /motion_target/target_speed_chassis /collision_monitor_state /local_costmap/costmap ;;
  V8)  echo "V8 — human walks across path. Cross in front of robot once; observe slowdown."
       timeout 60 bag V8_walking_human /cmd_vel /motion_target/target_speed_chassis /collision_monitor_state /local_costmap/costmap ;;
  V9)  echo "V9 — waypoint sequence. Will invoke goto_sequence kitchen living bedroom home."
       timeout 240 bag V9_sequence /plan /cmd_vel /motion_target/target_speed_chassis &
       sleep 1
       ros2 run r1pro_nav goto_sequence kitchen living bedroom home
       wait ;;
  V10) echo "V10 — RC override mid-goal. Send goal, then flip RC to chassis mode mid-path."
       timeout 60 bag V10_override /cmd_vel_nav /cmd_vel_teleop /motion_target/target_speed_chassis /controller ;;
  V11) echo "V11 — battery low. Stack should refuse to launch when BMS < 25%."
       ros2 run r1pro_bringup battery_gate --ros-args -p threshold:=99.0  # force fail
       echo "exit code: $?  (should be 1)" ;;
  V12) echo "V12 — aggressive goal. Send a 5m goal and check /motion_target/target_speed_chassis never exceeds caps."
       timeout 60 bag V12_caps /motion_target/target_speed_chassis /cmd_vel ;;
  help|*)
    cat <<HELP
Validation matrix (see README § Phase 11):
  V1   cold-start readiness
  V2   RC teleop 2m x 2m square
  V3   map a room (SLAM) — operator-driven
  V4   restart + AMCL re-localize
  V5   1 m forward goal via RViz
  V6   around-corner goal
  V7   stationary human in path
  V8   human walks across path
  V9   waypoint sequence (kitchen / living / bedroom / home)
  V10  RC override mid-goal
  V11  battery gate low-battery refusal
  V12  speed-cap compliance under aggressive goal
HELP
    ;;
esac
