#!/usr/bin/env bash
# Record one closed-loop trial (Table 5 of the paper).  bash record_trial.sh S1 asalp 03
# -> ~/asalp/trials/<scenario>_<config>_<run>/ (rosbag2, mcap). Start it BEFORE sending the goal, stop it with
# Ctrl+C after the robot has reached the goal (or after the abort).
#
# 2026-12-09:
#  * --include-hidden-topics: the action status (navigate_to_pose/_action/status) is a hidden topic and was never
#    recorded without it (missing from every bag of 2026-12-04);
#  * debug image name fixed (/perception/segmented_image/compressed) + front RGB (compressed, ~5 Hz, ~0.5 MB/s):
#    the video of the run, needed for the figures and to check detections afterwards;
#  * clicked_point (object positions clicked in rviz) and the map (transient_local, recorded once).
# 2026-12-11: + /perception/semantic_grid_viz (OccupancyGrid copy of the field, ~60 KB/s): rviz can show it on replay.
set -e
S=${1:?scenario S0|S1|S2|S3}; C=${2:?config geometric|closed|asalp|asalp_nomem}; N=${3:?run number}
OUT=${TRIALS:-$HOME/asalp/trials}/${S}_${C}_${N}
if [ -e "$OUT" ]; then echo "$OUT exists already: use another run number"; exit 1; fi
mkdir -p "$(dirname "$OUT")"
NS=/a300_00062
ros2 bag record -s mcap --include-hidden-topics -o "$OUT" \
  $NS/tf $NS/tf_static $NS/map \
  $NS/platform/odom/filtered $NS/amcl_pose $NS/initialpose \
  $NS/cmd_vel $NS/platform/cmd_vel \
  $NS/plan $NS/local_plan $NS/evaluation $NS/local_costmap/costmap \
  $NS/navigate_to_pose/_action/status $NS/goal_pose $NS/clicked_point \
  /perception/semantic_grid /perception/semantic_grid_viz /perception/timing /perception/segmented_image/compressed \
  $NS/oak_d_pro_w_front/image_color/compressed
